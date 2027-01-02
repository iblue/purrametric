# Hollow (Shell)

This document specifies how the feature Hollow (in the UI "Shell", in German "Wandung", in CADFS `shell`) turns a solid into walls of a thickness: the goal, the principle, the tables of cases, the errors and what is open. How the code is documented is in [writing-docs.md](writing-docs.md); the way to 9000 correct parts of the library is in [library-goal.md](library-goal.md).

## Goal

A solid B becomes walls of thickness t. The selected faces R are opened, all other faces become walls. The walls lie inside (B keeps its size) or outside (B grows by t). Without a selected face B is hollowed out closed: it gets a cavity.

The result is that of CADFS: the wall stands at every place perpendicular to its face with the thickness t, the edges between the walls are sharp where the offset faces intersect (no fillet that was not in the original), and the boundary of an opening lies on the surface of the opened face.

## Principle

**The walls are the difference of a body and its offset.** The offset O of B is the solid whose faces are the faces of B, each moved along its normal by its distance:

| Face of B | Distance d | Walls inside | Walls outside |
|---|---|---|---|
| stays closed | ∓t | −t (into the material) | +t (out of the material) |
| is opened | 0 | 0 | 0 |

Inside the walls are B − O, outside O − B (Boolean `Subtract`; where the two are nested, without it, see [Nested difference](#nested-difference)). With this everything concerning the opening follows from the Boolean, without a rule of its own: an opened face lies with distance 0 on its own offset. Where B and O lie on each other there (the same surface, the same side), nothing remains: that is the opening. What of one is not covered by the other is the boundary of the opening, the end face of the wall:

| Where the wall meets the opening | Boundary | from where |
|---|---|---|
| the wall leans away from the opening (box open at the top) | ring on the surface of the opening between B and O | piece of the face of B, keeps its name |
| the wall leans over the opening (bottom of a pocket opened) | strip on the surface of the opening beyond the face of B | piece of the face of O, `Side(Face)` |

Without an opened face O lies wholly in B (inside) or B wholly in O (outside), and the Boolean makes a cavity of it: a second shell.

**The offset is the regularized raw offset.** The raw offset R of B is the image of the boundary of B: each face on the offset of its surface, each edge where the offsets of its faces meet, each vertex where its edges meet (tables below). R is a closed, oriented surface like the boundary of B, but it may penetrate itself and be turned inside out in places: a round of radius r < t offset inward lies on the other side of its axis, two loops of a face whose offsets run past each other bound a piece that is traversed the other way round. **The offset O is the set of points that R winds around at least once** (winding number w ≥ 1). This is the rule of offsetters with mitre in the plane (raw offset, then union by the winding number), carried over into space. It explains every change of topology, without a rule of its own for it:

| R at a place | w | in O |
|---|---|---|
| embedded, with the topology of B | 1 inside, 0 outside | the interior of R |
| turned inside out: a face whose boundaries have run past each other or whose surface is offset beyond a center of curvature | −1 or 0 | drops out, the neighbors meet directly |
| penetrated: two parts of R run into each other (hole near the wall) | 2 in the common part | united, the penetration becomes an edge |

The same rule in the plane builds the walls of thin features: the offsets of a contour joined with mitres, and the wall the set the loops of all contours wind around at least once ([thin-features.md](thin-features.md), sections 3 and 4).

**The raw offset, object by object** (module `skin` in `pm-operations`, the same rules as for Offset Surface and Thicken, with one distance per face). It is built in the order of dimension, see the rules of Vertex, Edge and Face: first points of the new edges and vertices, each a point at given distances from the surfaces of the old faces, found from a known point; then the offset of each surface over the box of its face and these points; then the edges as branches through their points; finally the vertices on the edges. How far a face is offset beyond its boundary thus follows from the points and is not estimated. The tables of Edges and Vertices of the skin are the case S′ = S of the rule of the local face operations, every Face on its own Surface with the identity map ([local-face-operations.md](local-face-operations.md#edges-from-the-images-of-their-points)).

| Edge of B | in R |
|---|---|
| between two faces whose images of a point agree (\|n_a − n_b\| · d within the resolution): tangent with the same distance, or both with distance 0 | its image, the same on both offsets |
| without a side over the distance: two faces with the same distance other than 0 whose images part by no more than 0.001 mm ([edge-side.md](edge-side.md)) | its image, the parting in the tolerance of its vertices |
| a crease: two faces with the same distance other than 0, not stored as smooth and with a side, that closes at its ends (they keep one image) | its image under one face, on the offset of the other along the feet of its points, where the plan holds it within the largest local tolerance; otherwise the intersection of the two offsets (see A crease) |
| sharp | intersection of the two offsets: toward the convex side the faces grow up to there, toward the concave side they are trimmed there. The new edge is the branch through the point of both offsets next to the midpoint of the old edge ([Edges from their neighborhood](#edges-from-their-neighborhood)) |
| smooth, faces with different distance (a closed face tangent to an opened one) | two images, one on each offset, and between them the step surface (see Steps) |

| Vertex of B | in R |
|---|---|
| all faces with the same distance and agreeing images (one normal, or distance 0) | its image P + d·n |
| otherwise | the point at which the corners of its faces end, through which each of its new edges runs. Per corner it is a point problem on the old surfaces (image of the vertex, image of an edge against the distance of a face, three distances), see the rules of Vertex, Edge and Face |
| the corners end at points that one Vertex can hold | the centre of the smallest ball around them (`Vec3::smallest_ball`): from there the farthest is as near as it can be, half as far as from one of two. The tolerance is that of the old Vertex, and more where an Edge ends farther from the centre, at most the largest local tolerance (`MAX_LOCAL_TOL`, 0.001 mm). See [One Vertex for near points](#one-vertex-for-near-points) |
| the corners end at different points | see [Vertices that split](#vertices-that-split) |
| at a step | see Steps |

**A crease** (bug report 2026-12-19-183834). Two pieces of a varying round meet in an Edge that is tangent at its ends and creased between them, by up to 0.03 rad there; the flag smooth records only Edges tangent by construction ([fillet-variable.md](fillet-variable.md)). Across a crease at the angle α the images of a place under the two faces part by d · α, and the image under one face lies off the offset of the other by d · (1 − cos α) and the bend of that offset over the parting: second order. **Rule: between two faces offset on their own surfaces by one distance other than 0, an Edge not stored as smooth is its image where the crease closes at its ends: where they keep one image of their Vertices (`keeps_end`, as for every Edge whose places do not decide it). Its curve on the other face is the curve of the feet of its points, with their distance from the image in its tolerance (`feet_of`). Where that tolerance exceeds the largest local tolerance (`MAX_LOCAL_TOL`, 10⁻³ mm), or the feet are not found, the plan does not hold the image, and the next plan intersects the offsets (`Stop::Cut`). The offsets are intersected from the start where the images of the two faces part at an end of the Edge, and around a ring, an Edge without ends, which closes nowhere (`crease_kind`). The decision is the tolerance the plan stores, so an Edge in between is never lost.** The distance of the exact image under the first face from the exact offset of the other is at most the sum of four distances, each of which the tolerance of the plan holds: from the image to the curve the plan keeps on the fitted offset of the first face, from that offset to the exact one, from that curve to the curve of the feet on the fitted offset of the other face, and from that offset to the exact one (`CREASE_PLAN_TERMS`). So where the image lies off the exact offset of the other face by more than four times the largest local tolerance at one of the five places of the Edge, either way, no plan holds it, and the crease is cut before a plan is made, which saves the plan made again otherwise. The pieces of a round are tangent to its supports at the ends of their Edge, so the crease closes there and the images of the Vertex agree. Two planes creased by 0.003 rad part at the ends of their Edge as in its middle: the images of a Vertex there lie apart, the Vertex is where the offsets meet, and so is the Edge. A cylinder that goes on as a cone (a draft on one side of an extrusion of two sides) meets it in a ring that parts all around by d · α: its offsets are intersected, exactly as for a large angle. Where the crease opens towards the offset, the image under one face lies beyond the old Edge over the continuation of the other face, which grows to it: the plan holds the feet there as it holds the points of a sharp Edge (`hold_parted_image`). The image of the Edge under the other face, carried along, lies off by d · α, which is first order and was the tolerance of these Edges before; at 12 → 11.9 by 2 that is 6.1 · 10⁻³ mm, beyond any tolerance, and the feet lie 1.2 · 10⁻⁵ mm from the image. Intersecting instead cuts the offsets at a grazing angle, where their crossing is determined only to tol / sin α (step 3 below) and the tracing lost the Edge. Measured: hollowed by 0.3, the D-shaped block whose top chain is rounded from 1 to 2 (creases up to 0.0014 rad: the image lies 9.6 · 10⁻⁷ from the other offset, against 4.2 · 10⁻⁴ carried along); the joint of report 183834 at 12 → 11.9 hollowed by 0.5 and by 2, and at 12 → 11 by 2 and by 3, where the crease of 0.0028 rad is the image (9.0 · 10⁻⁶ and 1.4 · 10⁻⁵ mm) and that of 0.030 rad is cut (its plan would hold the image to 1.2 · 10⁻³ mm by 2). The plan holds that image to 9.99 · 10⁻⁴ mm by 1.75 and to 1.020 · 10⁻³ mm by 1.78, where it is cut; at 12 → 11.2 the cut comes between 2.4 and 2.5, at 12 → 11.3 between 2.9 and 3.0. The joint builds at every thickness tried from 0.5 to 3.5 between 12 → 11 and 12 → 11.98, 138 in all, the band of 1.78 to 1.80 at 12 → 11 among them, where the Edge was lost before. The ring of radius 10 between a cylinder and a cone drafted by 0.1° to 10°, narrowing or widening, hollowed inside or outside by 0.2 to 2 with the end of the cylinder open, builds as the closed form gives its volume and area, to 3 · 10⁻¹³.

**Steps.** At a smooth edge between faces of different distance (a closed round tangent to an opened face) the offsets lie apart in parallel; R connects them with the step surface, the ruled surface C(t) + s·n(t) along the common normal between the two images (the same surface as the side face of Thicken). The edge has two images, one on each offset. For the vertices on it: an edge that ends at a vertex at which one of its faces has a step ends where it meets the image of the step on this face, otherwise where it meets its neighbors. If the two edges of a corner of a face end at different points, the segment between them is an edge of this face and of the step surface; segments with the same ends are one edge. This explains the three cases of the library: the vertex of step, wall and bottom (the bottom face gets the segment), the sphere corner of three rounds at the opening and the mitre of two rounds (both steps share the segment). The image of a step on a face lies on that face alone, so its end asks nothing of the face past the step: at the mitre the image of each step on its round ends on the offset of the other round, although that round and the opened face are joined by a step too. Read at a vertex of four faces where an edge between two faces has a step at neither of them (the end of the band of a Lip inside its rim, [lip.md](lip.md), the first user): every corner of a face ends at its point; an edge whose two corners end at different points ends at the one it reaches first along its new curve, and the segment to the other is an edge of the face whose corner ends there and of the step face; a corner without a point and without a step leaves its edges to the corners of their other faces (`step_vertex_plan`). Where both corners of every edge end at one point, this is the reading above. The cells of the naming callback carry the IDs besides the names (`SkinCell::Face(FaceId, &Name)`, `SkinCell::Step(EdgeId, Option<&Name>)`), so that a caller that split faces or made edges before the skin tells them apart.

**Computation: the winding number is additive.** R is never built as a self-penetrating surface. Only valid solids are built, and O follows from them with the Boolean:

1. If R keeps the topology of B and does not penetrate itself (checks below), O is the solid that R bounds. A Face that keeps no region beside its neighbours is missing from it ([Faces that vanish](#faces-that-vanish)): then that solid stands only where [the proof](#the-proof-of-the-walls) does not refute it.
2. If the boundary of B splits into cycles, ∂B = ∂B₀ ∓ ∂M, whose auxiliary faces cancel each other and are moved like the face on whose surface they lie, then R(B) = R(B₀) ∓ R(M) and w = w₀ ∓ w_M. Where R(B₀) and R(M) are embedded, O = O(B₀) ∖ O(M) or O(B₀) ∪ O(M), exactly and without assumption about the position of the two. The decomposition that is built is the features at inner loops. That holds for R. Where the image of a Face ends beside no other, O is not what R winds around, and no piece knows of the ends of another: a solid built this way stands only where [the proof](#the-proof-of-the-walls) does not refute it.
3. What is neither embedded nor decomposable, or whose pieces fail or are refuted, is built from the images of its Faces alone, divided where they meet, whatever becomes of the topology ([The offset by the arrangement of its raw images](#the-offset-by-the-arrangement-of-its-raw-images)).
4. Where that gives nothing either, the offset fails with the object at which R changes topology (validity), and where the skin or the pieces gave a solid that is refuted, with the Face or the Edge at which its walls are uneven (`UnevenWall`).

The first of these ways whose offset stands is taken:

| Way | Gives an offset where | The proof is asked |
|---|---|---|
| the skin of B | R keeps the topology of B, but for Faces that keep no region | where a Face is missing |
| the pieces of B | the boundary of B splits at its shells and at features at inner Loops, and each piece has an offset | always |
| the arrangement of the raw images | the images reach as far as O, and no two bounds of O lie on each other within their tolerances where they part | always |

Each way builds the same offset where it builds one. The one before is taken because it needs less: a skin asks every Face about its neighbours alone, the arrangement every image about all others near it.

**Features at inner loops.** A loop L of a face F that bounds a disc on the surface of F (every inner loop of a plane, on a periodic surface one that does not wind around it) is the foot of a feature M: the faces beyond L, collected via their edges up to faces they reach only at inner loops (the other end of a through hole). The kind follows from the edges of its feet:

| Edges at the feet of M | M | B | O |
|---|---|---|---|
| all convex (hole, pocket, slot) | depression: the space the faces of M enclose | B₀ − M | O(B₀) ∖ O(M) |
| all concave (boss or rib within the face) | protrusion | B₀ ∪ M | O(B₀) ∪ O(M) |
| mixed or smooth | no feature | – | – |

B₀ is B without the faces of M, each face with a foot closed over it. M is closed by caps: the pieces of the surfaces of the feet within the loops. Each face of M is moved as in B, each cap like the face of its foot, so that the caps cancel in R(B₀) ∓ R(M). It is decomposed at all inner loops of B that are features. B₀ and each M are offset again by the same rule. If O is empty (a ring or a plate that is not thicker than 2t), the feature fails with `NoRoomForWalls`: nothing is hollowed out (reports 2026-11-26-234046 and -234137, "Shell 9 does nothing. Should error."; until 2026-11-27 the whole body stayed wall and the feature did nothing).

**Names.** The wall of a face is called `Offset(Face)` after the face whose offset it is (token `Offset`); a face of O on an opened face is called `Side(Face)`. The faces of B keep their names, also the pieces of an opened face that remain boundary. The body keeps the name of B. Edges and vertices are named by the namer at the end of the feature. A query of CADFS for `OFFSET_FACE` of a face names the wall `Offset(Face)`, one for `OFFSET_EDGE` of an edge the edge between the walls (or wall and boundary) of the two faces of this edge.

## Validity of the offset

The raw offset is built if it can keep the topology of B. The plan checks this before the World changes, and the offset is checked after building; what does not hold is taken by its pieces or by the arrangement, and where these give nothing it is a clean failure with the object that shows it, never an invalid body for the Boolean:

| Check | Error (`SkinError`) | Example |
|---|---|---|
| the surface has an offset over the face | `SurfaceEnds(Face)` | cone beyond its apex; a round of radius r ≤ t inward vanishes ([Faces that vanish](#faces-that-vanish)) and fails only where its neighbors do not close the gap |
| the image of a face does not fold over itself inside its loops | `SurfaceEnds(Face)` | a round of 16 in the crotch of a spout and a belly keeps a radius of curvature of 0.198 along the crotch: its wall folds from a thickness of 0.198 on (0.19 builds, 0.2 and 2 are refused) |
| every edge keeps length and direction | `Collapses(Edge)` | wall between parallel faces that run past each other; a face that keeps no region in the process vanishes |
| the offsets of a sharp edge meet near it | `EdgeLost(Edge)` | knife edge whose offsets run far apart from it |
| the corners of a vertex end in one point through which its edges run | `VertexSplits(Vertex)` | vertex with four faces at which a new edge would have to arise |
| the step surface has an area, and its corners close | `Steps(Edge)` | corner of a face whose edges end at steps of different edges |
| the loops of a face keep their sides | `LoopsPass(Face)` | plate thinner than 2t, hole whose offset grows beyond the outer contour |
| no two faces without a common edge intersect | `Crosses(Face, Face)` | cavity that grows into the wall |

The side of a loop relative to another is read at the nearest point of the other loop: in a lane to its left, at a corner that turns toward the face, to the left of both lanes, at a corner that turns away from it, to the left of one of the two. A lane on whose line through the corner the point lies within the tolerances tells no side there: the point lies on its extension beyond the corner, and the other lane decides; on the lines of both, the point lies on the loop. (A ring with a bar through its wall: the end of the arc where the bar left the outer circle lies on the extension of the edge of the bar inside the hole, whose corner with the inner arc is the place of the inner loop nearest to it.) Checked are start and midpoint of each lane. A loop that crosses another between these points, and a loop the plan does not compare at all (one whose lanes all lay on a face that vanished, rebuilt from the new edges where the faces around that gap meet), are found once the offset is built: the skin of every solid asks every face that changed with the exact test of the full check, which for the offset of a whole solid is every face, before anything takes a point in a face ([local-face-operations.md](local-face-operations.md#the-solid-taken-by-its-features), "A skin holds only where the Loops of each of its Faces bound a region"). The old tutorial part shows why: a block with a boss whose top edges are rounded with 5, a pocket in the boss 10 from its sides, hollowed by 5 inward. The rounds vanish, and the top of the boss meets the offsets of the sides along new edges that lie on the offsets of the walls of the pocket: its two loops lie on each other, and the nested difference raised a bug at a point in that face. Asked, the skin fails with `LoopsPass`, and the offset is taken by its features: the pocket is a depression, taken out of the offset of the block with the boss, of which nothing of the boss is left beside it.

## The offset by the arrangement of its raw images

Module `skin/arranged` in `pm-operations`, the last of the ways of `offset_solid` ([Principle](#principle)): where the skin of the solid fails or is refuted, and so do its pieces.

**Goal.** The offset O of a solid exists at every thickness; only its topology may differ from that of B. Where it differs, O is built without the question which Edge or Vertex of B becomes what.

**Principle.** *Every point of the boundary of O lies on the image of a Face of B, or on the normals over an Edge at which one image goes farther than the next.* So O follows in five steps:

1. **Raw offset** (`raw.rs`): the image of each Face, so large that together the images hold all of the boundary of O, whatever crosses whatever.
2. **Arrangement** (`operations/src/arrangement`, the one of the Boolean): the raw images divided where they meet.
3. **Choice**: a piece stays where O lies on one side of it and nothing of O on the other. It is cut wherever another image meets it, so one of its inner points tells it for all of it. Where O lies before the piece, on the side its normals point to, it stays turned round: a bar that stands on a plate near its side reaches over that side, and what reaches over lies on the image of the top of the plate from below.
4. **Solids**: the pieces that stay, joined along the cuts, close to the solids of O, as many as it has parts. They are asked what every feature asks of its result; with a Face that is not valid they are refused.
5. **Proof**: a piece was told at one point for all of it, which holds only as long as O ends at raw images alone. So the solids are asked like those of the other ways ([The proof of the walls](#the-proof-of-the-walls)).

Which Faces vanish, which Edges move onto other Faces and which Vertices split follows from step 3 alone.

The choice is made by the definition of the wall as a set of points ([The walls as a set of points](#the-walls-as-a-set-of-points)), not by the winding number of R: a bar offset by more than its diameter has its side turned inside out twice over, and R winds around its middle once again, though nothing of the bar is left. A piece is asked at one of its inner points, and at the next where that one is not told.

### The raw offset

Faces stay together where their images go on into each other over their common Edge: where they are tangent along it and move alike, where a step stands between them, where neither moves. Such a patch is one sheet, built by the skin. Over every other Edge the images part or cross, and each is taken as far as the ones beside it reach:

| Loop of a Face | Its place in the raw offset |
|---|---|
| every Edge holds the Face to its patch | the image of the Loop |
| no Edge does, and the Face lies inside the Loop | the outline of a box that holds the Face and all points at which the images beside it are met |
| no Edge does, and it winds around the Surface | the ring at the end of that box, or nothing where the Surface closes there at a pole |
| no Edge does, and it bounds a hole | nothing: the image covers it |
| some Edges do | the image of the Loop, run on where the images meet beyond the Face or straight over its Edge |

**A step beside a Face turned inside out** (`raw/step.rs`). Such a Face has no image, but it sweeps a wall: up to the centres about which it bends. Along a smooth Edge to a Face that stays these centres lie on the normals over the Edge, and where the image of no other Face comes past the Face turned inside out, that wall ends on them, as at a step between two images. So a step stands over the Edge, from the Edge itself up to the distance, and the choice keeps what bounds O of it. Beside a Face that moves there is none: its image goes on past the Face turned inside out ([The walls as a set of points](#the-walls-as-a-set-of-points), the first row).

**The sheet of a patch** (`raw/sheet.rs`). The Lanes of a Loop between two Edges that hold are free: of the boundary of the image there it is known only that it lies beyond every point at which another image is met. So a Face is not grown by one length along all its free Edges, which fails where two of them run together, part, or end at a round; where it has to grow it is led around those points by straight sides in the parameter plane, run of Lanes by run.

| Lanes of a free stretch | What bounds the Face there |
|---|---|
| the image beside each is met before it, or not at all | the Lanes |
| Lanes that follow each other, beyond each of which, or straight over it, an image is met | the convex hull of the Lanes and of the points met beyond them, each farther out by a quarter of the thickness, from the start of the first Lane to the end of the last |
| the same, where the hull goes around their start or end and the Edge that holds there does not run on out of the Face (the side below a round that stands on a ledge: from the foot of the round its Lanes turn by more than half a turn) | a line around the same points in the order of the Lanes that turns to the left alone, however far around |
| all of them, and they close in one Vertex around a hole of the Face | nothing: the image covers the hole |
| the one beside an Edge that holds and runs on out of the Face there | the hull as well, from the new end of that Edge; not around what lies on that Edge as it runs on, or beyond it: the image ends there |
| the one beside an Edge that holds and runs on into the Face: the inner angle between the two is more than a half turn | a slit along that Edge back to the Vertex, and from there what the rows above say |
| those between the two parts of an Edge that a hole cuts, both of which have to run on | an Edge that joins the parts: the images of the Faces on both its sides cover the hole up to it |

Where the hull goes around a Vertex at which it should begin or end beside a Lane that stays, or comes to it through the Face, along that Lane or past it, it takes in that Lane too.

All Edges that hold at one Vertex run on by one length: until they have crossed the images met beside the Vertex and come out of the hulls on all their Faces. Where the Faces on both sides of a free Lane are tangent at the Vertex, as two rounds are that end in a corner of the flat Face between them, their images touch in the image of the Vertex and go no farther there: the Lane asks nothing of the Edges that hold. The offset fails where such an Edge has no continuation on both of its Faces, would run on along a Lane that stays or comes around to its other end on a closed Curve, and where the hull reaches around the Surface or over a pole.

At an Edge at which the images cross before they come over it, each ends on the normals of its Face there: what lies beyond is what the crossing cuts away. A raw image that does not reach far enough leaves the boundary open, which is found in step 4 and never built.

### Images that coincide or touch

| Position of two images | Found as | What stays |
|---|---|---|
| on each other, their normals to one side (the walls of two coplanar Faces) | coincident Faces | one piece, of the Face that comes first by its id |
| on each other, their normals to opposite sides, O on both sides or on none (a gap or a plate of exactly twice the thickness) | coincident Faces | none |
| on each other, their normals to opposite sides, O on one side | coincident Faces | one piece, of the Face that stays as it is, not of the one turned round |
| one touches the other in a point or along a Curve | no cut, or a cut both sides of which are told alike | what an inner point of the piece tells, which lies away from the touch |
| the image of a Face lies on a Face that rests | coincident Faces | as the first two rows: the Face that rests is its own image |

**Open: a cut that ends beside a touch.** Where two images touch in a point in which their cuts cross, the trace of a cut may end anywhere in the zone of the touch. The Boolean of the pieces and the arrangement take it only where its end reaches the Vertex there within the tolerances, and refuse the offset otherwise (`IntersectionFailed`, `Unresolved`): a cut that ends beside its Vertex would leave the boundary open. Whether it reaches it depends on the steps of the trace. Found part 0f2178dd729f, two truncated cones with pockets sunk into their sides, united and open at both ends: the image of the wall of a pocket touches that of a cone. With walls of 0.5 to 2.4, 2.5 and 2.51 it builds. With 2.45 the end lies 0.00005 mm from the Vertex, where 0.00002 are allowed. With 2.49 the Boolean of the pieces leaves a region untold (`Unresolved`); that has not been looked into. Main of 2026-12-27 (d7546bb8d) built both, 4,146.956 and 4,203.524 mm³, which fits the volumes of the thicknesses beside them, but not 0.5 to 1.5. The trace would have to be led to the touch itself.

## The walls as a set of points

Which Faces drop out and how the pieces of a solid are combined follows from the topology and from R. Whether the solid built that way is the offset is asked of a definition that knows neither: the wall W is what the images sweep on the way from their Faces to their places, all starting and arriving at once (`skin/wall.rs`). O is B − W for walls inside and B ∪ W for walls outside. Over its Face an image passes over every point no higher than its thickness. An Edge is smooth here where it has no side over the largest of the thicknesses ([edge-side.md](edge-side.md)). Beyond an Edge the image goes on as far as that of the Face across lets it:

| Edge, seen from the side of the wall | The image goes on beyond it |
|---|---|
| smooth or closing, the image of the Face across is turned inside out beside it, or has shrunk to a line there | up to the image, or to the Surface at rest, of the Face behind that one, as if the two met in a closing Edge; nowhere where the image is turned inside out itself, since that Face drops out as well |
| smooth, both Faces of one thickness | nowhere: there the image of the other Face goes on |
| smooth, of two thicknesses | nowhere: the step stands over the Edge. Past its end, beside an opening Edge, the plane across that Edge ends the image, as it ends the step ([edge-ends.md](edge-ends.md#at-the-end-of-a-step)) |
| closing (concave), the Face across moves | up to the image of that Face where that has stayed behind so far that the two meet beyond the Edge; else nowhere: there the image of the other Face passes as well |
| closing, the Face across rests | up to the Surface of that Face |
| opening (convex), the Face across rests | up to the Surface of that Face, run on beyond the Edge |
| opening, the Face across moves | up to where both images pass at the same share of their ways: the mitre. From the share on at which the two meet beside the Edge no more, nothing is told: a plane and a round hole that leave an acute Edge between them part before their whole way, and what ends the image of the plane from there on, the two do not say |

The first row is the rule of the [Faces that vanish](#faces-that-vanish), said of points: a Face whose image keeps no region drops out, and the Faces beside it meet where their images cut. An opened Face beside a round of radius 2 and a wall of 3 behind the round: the wall is 3 thick up to the plane of the opening. Which Face is behind the round, the place of the round nearest to the point tells: a point past the centre of the round, beyond the Edge of the wall, lies nearest to the other Edge of the round; before the centre it lies over the round itself, whose image passes over it. Where the image of the next Face is turned inside out as well (two rounds in a row, the ball at a corner), the same is asked of that one.

**Open: past the end of a round that is turned inside out.** What goes on across such a round goes on past its ends as well, also past one at which the round goes on smoothly into a Face of another thickness, a ball that is opened: up to the Surface of that Face. The image of the round itself went on over nothing there as long as it was not turned inside out: it ended on the normals over that Edge, as that of the side beside it does over its own Edges. So by the first row the wall jumps where it comes to be as thick as the radius: beside a corner at which the Edges of the side make an acute angle, points past the end of the round belong to it from the radius on and not before. What is built is steady: a block with leaning sides, hollowed from an end that is opened together with its rounds of 10 and the balls between them, keeps 168,620.002 mm³ with a wall of 9, 182,877.350 with 9.9, 184,278.011 with 9.99 and 184,433.360 with 10 (`hollow-at-the-radius-of-the-rounds`); from 10.01 on it is refused (`SurfaceEnds`). With 10 the skin, its pieces and the arrangement all give up, and Thicken builds the walls, of which no proof is asked; asked, it would find them too thin there. To decide: whether what goes on across the round ends at such an end of it too, wherever its normals do not cross across the Edge. The first row, the proof and the check of the walls that does not ask the kernel then change together, with these four volumes as the test.

Far beyond an opening Edge, over one and a half thicknesses from it, the place of the point alone does not tell: the image of a bent Face can have met that of the Face across on the way and have left it again. So the way is followed, on the image itself as it lies when it passes over the point, from over the Edge to the point, and both images have to pass at every place of it. The straight line between the two would cut through what the image goes around: from the side of a bar around the bar to its far side.

At a Vertex the Edges of the corner of the Face decide together: at a corner of the Face that looks outwards the image ends where either Edge ends it, at one that looks into the Face where both do. Two Edges that run on along each other from their Vertex meet about a cusp of the Face, which looks outwards, or about a slit, which looks into it: which of the two, the other Edge tells as far away as the wall is thick, where it has bent off into the Face or out of it. Past the tip of a cusp a point lies beyond both. Such a cusp ends the top of a ledge below a round, where the round goes on smoothly into the side of the part; past it the side counts instead of the round, as past every end of an opening Edge the Face onto which the one across goes on there over a smooth Edge. So do Edges in a row that are shorter than the wall is thick (`skin/outline.rs`): the image covers what they bound once each has gone as far out as the image goes on beyond it, and of three Edges the middle one tells which of its neighbours counts. Past the side of a notch in the outline of a Face it is the outline where the image of that side has come by; where that side stays it is the floor of the notch, and past that its other side, whose image closes the notch over. A Loop that lies near a point as a whole is opened at its corner farthest from the place of the Face nearest to the point: a hole past which the images of all its sides have come is gone, while the sides, each on the other side of its corners now, still bound it. An Edge that bends around so far that a place on it lies beyond the Edge it meets at the corner (the end of a cylinder cut open along two lines, which turns by more than a right angle past them) goes by neither: on the way from that place to a point nothing crosses the other Edge, so that this ends nothing there; and into the gap between the two ends of the bent Edge the image goes on from both of them, so that it ends there where both the Edges at these ends end it. An image that goes on over an opening Edge up to the mitre ends, where a closing Edge meets the opening one, at the image of the Face across the closing one: behind that image nothing of it is left but what that image passes over itself, its own Edges to the two Faces left aside. A bar that stands across the side of a plate reaches over it only from the image of the top of the plate on; behind the round wall of a notch in a drafted side and below its floor the image of the side holds the wall, though its foot lies in the mouth of the notch. A slower Face that leans over a faster one from an opening Edge ends its image over it as well, but only as far along the Edge as the slower Face goes: past an end of the Edge at which that Face goes on smoothly into one of another thickness, a step stands, and beyond it the slower image ends nothing (one plane of a chamfer around a rounded top that stays, while the cone beside it moves). Where more than three sharp Edges meet and the wall opens at all of them, Faces that do not lie side by side end each other's images as well (the pyramid, whose tip splits).

Every Face in reach of a point is asked at its own place nearest to the point. Where that place lies on an opening Edge, at a corner on either of the two there, and the point beyond it, the image of the Face across goes on over the same Edge, and of the two the one that comes last passes over the point. So that Face is asked beside the Edge as well, even where another of its Edges lies nearer to the point; where the point lies over that Face, its own nearest place tells. Past an end of the Edge the outline of the Face across can come nearer to the point along its next Edges, and the place there decides. The Edge between the mantle of a bar and a slot along it ends at the open end of the bar: before that end the image of the mantle goes on over nothing, although it would past the end of the slot's Edge alone.

A point counts as told only where every bound that decides lies more than `NEAR` (10⁻⁴ mm) from it, and it is asked five times as far before and behind a Face. Past an end of a bent Edge the line of the Edge is only its tangent: how far the Edge run on has left it there is known from its curvature at the end, and up to twice as far from the line nothing is told. Between the planes across the two Faces of an Edge without a side it is not told on which side of the Edge a point lies: the images go on into each other there, and both pass over it. The planes part by the angle times the height, over the wall by no more than 0.001 mm.

### The proof of the walls

A skin that keeps an image of every Face is R itself, and nothing more is asked of it. A Face that keeps no region is left out of the skin, and that says nothing of its image: the round over an Edge that moves in by more than its radius leaves nothing behind, but the top of a boss that moves down past the foot of the boss bounds a pit below it, and the Face the boss stands on closes over the pit, with a wall there as thick as the boss is high. The pieces of a solid are offset each by itself, and none of them knows where the image of a Face ends beside those of another piece. So in these two cases the definition is asked (`skin/proof.rs`), at places spread over all that can bound O: where the wall can end beside no image, on all images, and on all Faces of the solid that was built. It is asked three-valued, and only what contradicts it is refused. The solids of the arrangement are asked as well: each piece of an image was told at one point for all of it. At a corner where three chamfers meet and a passed round ends, the place over the middle of the corner lies beyond the normals over the round, but the image of the corner bounds O on their other side: told at the one point, the piece is gone, and the wall there is thinner by what that image cuts off. An offset that is refuted is taken by the next way like one that fails; where none stands, the place at which the skin or the pieces were refuted is what is told, the skin first. That the arrangement was refuted is not told, but why the ways before it failed: the wall that refutes it is the one that chose its pieces, so the two contradict each other, and that shows no place at which the walls of the solid cannot be even.

| Asked | Where | Refused as |
|---|---|---|
| the ends of the wall (`Wall::ends`) | on six normals over each Edge beyond which an image does not go on, smooth or closing, each at four places and beside the image itself | `EndsOver(Edge)`: the wall ends there, and no Face of the result stands on the normals |
| the images of all Faces, those that rest among them (`Wall::images`) | at places on six lines across each image | `Lacks(Face)`: the image bounds O there, and no Face of the result stands there |
| the Faces of the result | at places on six lines across each | `Exceeds(Face)`: the Face does not bound O there; named is the Face of B nearest to it |

What is asked first is the most precise about the place: over an Edge at which the wall ends the other two are often contradicted as well. The user reads it as `UnevenWall` with the Edge or the Face.

| Part | What was built | What is asked for |
|---|---|---|
| a plate 20 high with a boss 3 high, a wall of 4 under the top of the boss alone | the plate without the boss, 3 of wall under its top | a pit 1 deep below the foot of the boss |
| a pocket 3 deep, open at its floor, walls of 4 | a cavity that ends 1 below the floor | the cavity open at the floor, the walls ending on normals over the rim of the pocket |
| a block, the top and the front open, the round of 2 between them not, walls of 3 | the round gone with the two Faces | the part of the round before its centre, 2 thick |
| a disc whose side leans inwards by 5° over the open bottom, the Edge between the two rounded by 2, walls of 2 | the image of the side goes on over the round, and the opening takes a strip 0.17 wide off the round, a Face that is not opened | the opening ends at the round, as it does with walls of 1.999 |

**Cost.** An offset whose skin keeps an image of every Face is asked nothing and costs what the skin does. Where a Face is lost, 36 places on every Face of the result, as many on every image and 24 over every Edge at which the wall ends are asked, each for the Faces of B nearest to it. On a machine under load (2026-12-27) that made the Hollow of a rounded Loft with two columns on it (found part 1c046d4d97e8) 2 to 4 s slower, 11.8 to 12.5 s against 8.9 to 10.1 s, and that of another one (3ee754e8f778) 3 s, 13.4 s against 10.2 to 10.6 s: 98 and 110 billion instructions against 69 and 81, in the first of them 23 % for the places on the Faces of the result and 15 % for the nearest Faces. The highest share is that of a small part (9c7396c04730), 0.87 against 0.21 billion. No place depends on another; to ask them side by side, the projections kept between them would have to be shared among threads.

## Edges from their neighborhood

**Principle.** *The raw offset keeps the topology of B. So each of its sharp edges is the continuation of an old one, and a point of it follows from a point of the old edge.* The intersection of two offsets is here not a question "where do these surfaces meet?", but "where has this point moved to?". Only where parts can meet that are not neighbors in B is there a search.

The rule for a sharp edge:

1. **Points.** At five places of the old edge (start, end, three in between) the point at the distances of its two faces in the plane across the edge as a face carries it there ([The plane across an edge that its faces carry](#the-plane-across-an-edge-that-its-faces-carry); for an offset the plane through the place perpendicular to the tangent of the old edge) (`beside`, `MeetingPoint::beside_feet`: three equations in the three coordinates, the Jacobian matrix are the three normals). It is sought beside the images of the place: each image carries the place to a point of its own, around which it is its tangent plane to first order, and Newton starts where the two tangent planes meet in the plane across. Its first estimate of the parameters of each foot uses the same linearization. Project the displacement to the common point into the two Surface derivatives at the old foot and bound the result by the Surface domain. Where those derivatives give no resolved basis, keep the old parameters. A large translation can take the common point past the end of a loft. There the curvature on the original side of the join can send a foot search in the wrong direction even though the straight continuation contains the point. The old point is no start: where an image moves the place by more than its radius of curvature, the old point lies nearer to another meeting of the three (the foot of a boss that stands out of a side by a sliver, moved across by more than its radius: the old place lies inside the moved cylinder beyond its axis, nearest to the arc opposite the one sought, and the Edge would be followed from there around the wrong side). The new curve of two offsets can be so much smaller than the old edge that the plane across the old one misses it: the mitre of two rounds of 3 hollowed by 2.5 is the same half ellipse at a sixth of its size inside the old one. Where no place between the ends has a point the branch can be followed from, the middle one is followed from the old edge while both faces move (`MeetingPoint::followed`), and where that succeeds the others too: at each share of the way it lies on the intersection of the offsets by that share, and the next point is sought in the plane across the current curve, not the old one. A step whose point is missing, or over which a normal turns by more than 60°, is halved, down to a thousandth of the way. Where the faces are not offsets of their own surfaces, one of them is the band of a blend (it exists over its sections only, and the pieces of the old curve moved to a followed place can lie beyond them), or the way ends in a tangency, the place has no point. Where the faces are tangent at a place and have the same distance, the point is the image of the place.
2. **Regions.** Each piece of the old curve of the edge between two places, moved by how far the point at each of its ends lies from it, plus the foot points of the points of the vertices: this determines over which region each surface is offset. The region is the box of the face and these parts, each on its own, not the box of all of them: a face whose new edges leave it in a few places has a box over those places that holds places of its surface no new edge or vertex comes near, where the surface may have a centre of curvature closer than the distance (decided on 2026-12-15, below). Beyond that the surface gets room for tracing as far as its offset has it (`offset_with_room`): all of it; otherwise for a closed form what it has of it (a cone up to the apex), and for a proven or fitted offset the largest share of the room on each side over which it is a surface, searched to an eighth of the room. In a direction in which the region thereby covers a period of the surface (next to a pole a step along the pole has no length), it is exactly one period around the middle of what is held.
3. **Curve.** From the point near the middle the branch is traced to both sides up to the end of the regions, without search, with the proofs every traced intersection curve has (`GeometricAlgorithmsSurface::branch_near`). It runs through that point within the zone of the crossing of the two offsets there (`on_crossing`): the point lies at the distances of the two faces and the branch on the offsets, each within its tolerance of where those distances put it. Two surfaces that cross at the angle α and whose normal curvatures differ by at most κ part at the distance x across their crossing by x · sin α + κ · x² / 2 at most, so the zone ends where that reaches the tolerance: tol / sin α at a large angle, √(2 · tol / κ) where they touch, and nowhere for two planes that lie on each other. At 0.0033 rad, with a tolerance of 2 · 10⁻⁵ mm and κ = 0.26 / mm, the zone is 5.4 · 10⁻³ mm; a crease at such an angle between two faces moved by one distance that closes at its ends is its image instead (A crease, under [Principle](#principle)). The new edge runs along the branch in the direction that keeps the side of each of its faces it ran on ([The direction of a new edge](#the-direction-of-a-new-edge)).
4. **Ends.** From the vertices.

There is no choice among branches, because only the one arises.

| Edge | known points | Curve |
|---|---|---|
| between faces with the same image (smooth, or both distance 0) | none | its image; for a sharp edge between two faces at distance 0 only where its stored curves hold the new edge (analytic, or both its vertices keep their place), otherwise the row "sharp, one of the faces with distance 0" below with the images of its places as its points ([local-face-operations.md](local-face-operations.md#an-edge-whose-image-surfaces-cross-where-its-images-agree)) |
| at the boundary of the faces (one face) | none | its image |
| smooth, different distances (step) | none | two images and the step surface |
| sharp, open | five | the branch through the one near the middle; on a branch that closes, the Edge runs from its new start to its new end in its direction less than one turn: the turn of each end is the one in which the old Edge reaches it from that point (`EdgePlan::in_turn`), and where the new Edge keeps only a short part of the old one beside the point (a ball grown over most of the curve where it cuts a round), its ends lie whole turns too far apart and its end is taken back by them (`new_range`); vertices that pass each other still collapse it |
| sharp, closed (ring) | five | the branch through it, which must close and wind around each image as the old ring winds around its Face (`Surface::turns_between`): it continues the old ring, and a branch that closes another way (an oval on the side of a column where the ring went around it) is no continuation; otherwise `EdgeLost` |
| sharp, offsets with closed form (two planes, common axis) | five | from the closed form the branch through it |
| sharp, one of the faces with distance 0 (boundary of an opening) | five | the branch through it |
| sharp, no point between the ends (the offsets do not meet next to the edge) | none | `EdgeLost` |
| sharp, the offsets touch at the point instead of intersecting | – | `EdgeLost` |
| sharp, the branch leaves the region of a Face short of a known end (the edge moves differently between its points than at them) | five | the region of that Face grows and the branch is followed anew ([Where the branch leaves its region](#where-the-branch-leaves-its-region)) |

The search remains the general case against which `branch_near` is tested. Offset Surface and Thicken use the same `skin`.

### Where the branch leaves its region

The region of a Face is told by five places of each Edge. Where two Faces cross at a small angle, the new Edge can move much farther between the places than at them: at the slanted end of a tube, cut at 40 degrees, up to 2.2 times the thickness between them and 1.2 times at them. The branch followed there ends on the border of the region, although both surfaces go on.

*Rule: a branch that ends where only the region ends, short of an end of its Edge, has left the region if every one of the five places has a point. The region of the Face whose border it ended on grows, only the offset of that Face is made again, and the branch is followed anew.* A place without a point tells that the offsets have parted there, and the branch ends or runs away however large the region is: in `offset-a-face-of-a-cut-bin` a round and a cylinder no longer meet at the middle of their Edge, and both ends of the branch run down the cylinder for ever. A state of its own tells it (`PlannedEdge::leaves`), apart from a surface that ends and from an Edge that is lost. Any other Edge on that Face is followed again only where the offset over the larger region is another surface, as a fitted one can be.

Whether a branch stops short of an end is told by the feet of the two known ends on it, in the direction of the branch (`left_at` in `skin/edge`):

| The feet of the two ends | Short |
|---|---|
| an end lies beside the branch, its foot at an end of the branch | at that end of the branch |
| both on the branch against the order of the Edge, the place it was followed from after both or before both | at the end of the branch beyond that place: the branch nearly closes, and one end of the Edge is reached the other way around |
| both on the branch in the order of the Edge, the place beside both | nowhere: the new Edge keeps a part of the old one beside that place |
| both on the branch against the order of the Edge, the place between them | nowhere: the Edge has collapsed |

The bound comes from the crossing. Two offsets that move by at most d and cross at the angle α meet within d / sin α of where they were. The place of the crossing is known to the linear resolution over sin α, which must not exceed the largest local tolerance, so no crossing is determined below sin α = 1/100 (`open_sine`); there the new Edge is the curve between its two images (`EdgeKind::Bisector`) and nothing is followed. The room of a Face doubles up to 100 times the largest distance, at most seven times. A Face stays as it is at that bound, where its offset does not reach farther, and where it is made one with another over a band and would leave the surface they share; the plan then goes on with what it has.


### Sliding contacts

On the [rounded end of a slot](../kernel/parts/bugs/slide-the-end-of-a-rounded-slot-along-both-tangent-walls.test.toml), a motion along the pipe shortens both walls. The old and new contact Curves bound a strip of the stationary wall. Closing that strip with a separate step would duplicate part of the wall.

| Contact on a smooth Edge | Construction |
|---|---|
| Both images coincide and remain tangent | Keep the common image |
| One Face moves, and its image still lies tangent to the stationary Face at all measured places | Carry the Edge with the moving Lane and fit the stationary PCurve to the moved Curve |
| The images separate with equal normals and the contact cannot slide | Keep the two images and close the step |
| The normals separate | Follow the intersection |

The location of a sliding Vertex comes from the common image under all moving Faces. A stationary Edge incident there can be shortened to the foot of the new Vertex. The complete contact Curve must agree with the PCurves on both Faces and every incident Curve must pass through the Vertex within the local tolerances.

### The plane across an edge that its faces carry

A point of the new edge needs a third condition beside the two images of its faces: a plane that the new curve crosses. For an offset the plane across the old edge at the place is that plane: an offset moves the place along the normals of the two faces, which lie in it, and keeps the direction of the edge. An image of another kind does not: the walls of a slot turned in its plate by a quarter turn turn their edges with the top of the plate with them, and the plane across the old edge then runs along the new one and holds no point of it (`EdgeLost`); a torus shifted by more than its small radius moves its circle on a cap that stays, and the planes across the old circle, through its old axis, miss the new one.

**Rule: a face carries its edge with its image, the place to its image of the place and the tangent of the edge to the direction of its lane on its image. The new curve lies on the images of both faces, so the edge as a face carries it is the new curve as far as it stays on the image of the other face. The plane across is taken across the edge as the face carries it whose image of the edge stays nearer to the image of the other face: at its image of the place, across its image of the tangent.**

How far the edge as face k carries it leaves the image of the other face is measured to first order at each place: the distance of its image of the place from the tangent plane of the other image (at the other image of the place), plus the rate at which its image of the tangent leaves that plane (the sine of their angle) over the room of the edge, the longest distance by which an image moves one of its places. The first term tells a face that has shifted the edge away from where the other image is, the second one that has turned it out of the other image. The largest value over the five places counts, and one face carries the whole edge (`Carried::carrier`), so that the points of the places follow each other along the new curve as the places do along the old.

| The edge as its two faces carry it | Carrier | Example |
|---|---|---|
| one stays nearer to the image of the other face | that face | a wall of a slot turned in its plate against the top, which stays: the wall carries the edge onto the top, the top keeps it where the wall no longer is. A torus shifted along a cap that stays: the same |
| both alike, within the linear resolution | the first | offsets of both faces: both carry the edge within the plane across the old edge, the plane of the rule as it was |
| only one face carries a direction of the edge at every place | that face | |
| neither does | the first; a place without a direction has no point | |

Where the images cross across the edge as both faces carry it (a round drafted alone beside the side it was tangent to: above the neutral plane the two images do not meet along the edge), either plane lies along the crossing, no place finds a point, and the edge is lost, as before.

### The direction of a new edge

The branch of the intersection has two directions, and the new edge runs along one of them. An image may turn the edge by any angle against where it was (the walls of the slot by half a turn: every new edge runs against the old one), so the old tangent does not tell which.

**Rule: an edge keeps the side of each of its faces it runs on, and stays as convex as it was. The new edge runs along the crossing of the images of its two faces, n_a′ × n_b′ at the point it is followed from, in the sense in which the old edge ran along n_a × n_b at the place of that point** (`kept_direction`).

| The faces and their images at the place | Direction of the new edge |
|---|---|
| the faces cross along the edge, and so do their images | s · (n_a′ × n_b′), with s the sign of the old tangent along n_a × n_b |
| the faces touched along the edge (a smooth edge that becomes sharp), or the place is one whose second lane lies on the edge drawn into this one | the old tangent: no crossing before tells a sense |

For an offset both rules give what was built before: the plane across the old edge, and the old direction.

## The point of a Vertex whose offsets meet more than once

Three offsets can share several points. The bottom and the slanted end of a tube meet in a line, and that line passes through the offset of the tube twice, 45 mm apart at 7.5 mm. A search from a place beside the Vertex finds one of them, which one depends on where it starts, so the corners of the three Faces could end at different points.

*Rule: the point is a property of the Vertex, not of the Face that asks. It is the one the Vertex moves to as the distance grows from zero, followed along the way its three normals give (`MeetingPoint::followed_corner`).* All corners of the same three Faces ask for it over the Faces in the order of their IDs, so they get the same point to the last bit.

What tells a point from its neighbour is the sense in which the three normals turn, the sign of n₁ · (n₂ × n₃): along the curve of two of the offsets the next common point passes the third from the other side. A step along the way holds where that sense stays and no normal turns by more than 60°; otherwise it is halved, down to a thousandth of the way. No point is chosen by its distance.

| On the way | The Vertex |
|---|---|
| the point keeps its sense to the end | has that point |
| it meets its neighbour: the three normals lie in one plane, and beyond that the offsets share neither | is gone from that distance on; Vertices that are gone together leave a gap ([Faces that vanish](#faces-that-vanish)) |
| the same, and no rule closes the gap | the error `VertexEnds` names the Vertex and how far its Faces had moved |
| two of the Faces are tangent at the Vertex across an Edge, as a round and the wall it runs into: their normals are one within what the Faces are known to, and the sense is noise | the way is not told, and the error names no size; the point comes from the image of the Edge, or is sought as in the next row |
| the three normals lie in one plane at the Vertex itself, a Face has an image that is no offset of its own surface, or the Vertex lies at a gap | the way is not told: the point is sought from the new Edges beside the Vertex, as before |

Between three planes the point moves in a straight line at one speed, and the way is one step. Otherwise it takes eight, each with one point problem.

## Edges with a tangent end

Signed off and built on 2026-11-25. The occasion is the bug report 2026-11-25-182236: loft from a circle to a rectangle, hollow 9 mm inward, both ends open. The sides merge tangentially at the circle and meet sharply toward the rectangle.

**Principle.** *What the raw offset already knows about a sharp edge is not searched: if its faces are tangent at a point P and have the same distance d, then Q = P + d·n is a point of both offsets and thus a point of the new edge. The new edge runs straight on through every such point.*

Why "straight on" does not happen by itself there: in Q both offsets have the same normal. Their difference across the tangent plane is of second order there, in the frequent case an indefinite form Q(x, x), and the intersection consists of two branches that cross in Q. One continues the old edge, the other is the by-product of the extended surfaces. On the first, n_a × n_b changes sign in Q (the angle between the faces goes through zero), on every path that turns off onto the other branch in Q it does not. The tracing keeps the sign and therefore turns off.

The ends of the edge come from the vertices as before. Whether the new end lies before or behind Q is therefore not a case: the curve always runs through Q to the end of the regions, and the vertex cuts it off.

| Faces of the sharp edge at its end P | Form of the offsets in Q | Curve |
|---|---|---|
| intersect | – | the branch through the start point, as above |
| tangent, same distance | indefinite: two branches cross | the branch through the start point up to Q, beyond Q the same branch straight on: of the four half directions in Q the one opposite the arriving one. One curve, its tangent is continuous in Q |
| tangent, same distance | definite: the offsets touch only in Q | `EdgeLost` |
| tangent, same distance | degenerate: higher order, the directions coincide | `EdgeLost` |
| tangent, different distances | – (the offsets lie apart in parallel there, Q does not exist) | the branch through the point near the middle; next to the end the edge has no point |

The first row is today's rule. If Q is at the same time the new vertex (all faces of the vertex with the same distance), the row "its image" of the table of vertices applies unchanged, and the curve runs beyond its end.

**Where it is:** the skin (`edge_plan` in `pm-operations`) collects per sharp, open edge the ends at which its faces are tangent and have the same distance, and passes their points Q along. `branch_near` takes them as known points of the intersection curve; the tracing ends in them, and `branch_through` attaches the opposite half. Within the zone s₀ = √(tol/\|Q(x, x)\|) the surfaces lie closer together across the branch than Q is away, the points of the halves are not exact there. The common curve is therefore the first half up to its last node outside the zone, two quintic pieces that meet in Q (point, half direction, curvature), and the other half from its first node outside. Halves in closed form on one curve are this curve over both regions. The offset of the loft is exact ([offset-surface.md](offset-surface.md#stages), stage 3); with a fit the surfaces would have two arms of a narrow hyperbola instead of the crossing.

The row "indefinite" also hits two rounds of equal size that intersect in an ellipse and are tangent at one end of their edge (6 parts of the library): there the curve is the ellipse over both sides of Q.

**The vertex at a tangent end.** The corner of three faces, two of which are tangent at the vertex, does not get its point from three distances starting from the vertex: the three normals lie in one plane there.

| The two tangent faces | Point of the corner |
|---|---|
| same distance: the offsets touch in Q and cross in two branches, and each branch reaches the third face | the point on the branch that leaves Q along the old edge: Newton starts where the line through Q along the edge reaches the distance of the third face to first order (`MeetingPoint::leaving_touch`). If Q itself lies at the distance of the third face, it is the point |
| different distances: the offsets lie apart in parallel at the vertex | the point at the three distances, searched from the point of a new edge of the corner next to the vertex; it lies a multiple of the distance away, where the straight extended wall meets the other face ([Extension of the loft](#extension-of-the-loft)) |
| a smooth edge between them | where the image of this edge reaches the distance of the third face |

**Not covered:** an edge whose faces become tangent in its interior (convex, then concave). The same rule would apply to it, but the point P would have to be searched on the edge.

### Measurement (part 182236)

Release, native, one thread: before, `VertexSplits` after about 2.6 s; with the offset surface over the loft instead of the fit the same failure came after 24 ms; with the rule above the hollow builds in 88 ms. Volume 277,945.95136 mm³ against 277,945.95162 mm³ from an independent integration of the cross sections (exact offsets of the ruled surfaces, per height the corners with Newton).

## One Vertex for near points

The corners at a Vertex of B can end at points a little apart, although nothing splits there:

- **Smooth Edges that turn a little.** The kernel stores an Edge as smooth where its Faces turn by an angle α that parts them over their size by no more than the tolerance of the Edge. An Edge without a side over the distance ([edge-side.md](edge-side.md)) is treated the same, stored as smooth or not. α need not be 0, and over the distance d the images of a Vertex under the two Faces part by α · d. Example: 0.00037° over 5 mm, 0.00003 mm.
- **A corner that two rounds share.** Two rounds end on a crease up to 0.001 mm apart, and the Fillet puts one Vertex between the two ends, with a tolerance that holds both ([fillet-centres.md](fillet-centres.md)). An offset by d carries each end along the axis of its round, and their distance grows or shrinks by the factor (r + d) / r.

**Rule: the points are one Vertex where a ball around them, its own size and the tolerances of the Edges fit within 0.001 mm (`MAX_LOCAL_TOL`).** The Vertex lies in the centre of the smallest such ball (`middle_of`), and every new Edge has to run past it no farther than the radius of the ball, the tolerance of the old Vertex and its own tolerance together. The order of the tries (`vertex_plan`):

| Try | The points lie from the centre at most | Free ends of a boundary |
|---|---|---|
| 1 | the tolerance of the old Vertex | as the Surfaces give them |
| 2 | the same | where the Curves themselves meet |
| 3, 4 | 0.001 mm | as 1 and 2 |
| otherwise | the Vertex splits, or the operation fails with `VertexSplits` | |

- Between such Vertices runs the image of the smooth Edge under one of its Faces. Where the Faces open towards the offset, the other Face has to grow by α · d to reach it, as across a crease (`hold_parted_image`).
- At the boundary of a sheet and at the end of a step the rule of [edge-ends.md](edge-ends.md) decides where the Faces end. There the Faces around the Vertex that go on into each other over smooth Edges share the middle of their images (`shared_images`), and the tips of the sharp Edges beside them stay where that rule puts them.
- The centre and not one of the points, because from one of the points the others are up to twice as far away. A shared corner whose ends lie 0.00137 mm apart fits in the middle and does not on either end.
- One Vertex and not two with an Edge between them: such an Edge would be shorter than 0.002 mm, and an Edge has to be ten times as long as the tolerances at it. The next round or offset at one of its ends would make it too short.
- Points that agree within the linear resolution are the first of them, so that nothing moves where nothing parts.

## Vertices that split

Signed off on 2026-11-25, built on 2026-11-26 for Hollow and Offset Surface (module `skin/split` in the kernel).

The occasion are the bug report 2026-11-25-201929 (Hollow) and the 11 parts of the library that fail at `VertexSplits`. It replaces open point 3. A Vertex at the boundary of a sheet, and the end of a step, follow the rule of [edge-ends.md](edge-ends.md) since 2026-12-24.

**Principle.** *A corner of a face ends where its two new edges meet on the offset of the face. A vertex becomes as many points as its corners have different ones; the segment between two points belongs exactly to the faces whose corners it separates.* The rule of steps ("if the two edges of a corner end at different points, the segment between them is an edge of this face and of the step surface") is its case with one step.

Whether the faces of the skin go all around the vertex decides to whom the segment belongs:

| Vertex | Corners | in R |
|---|---|---|
| one point for all corners | meet | the vertex, as today |
| at a step | end differently | segment between face and step surface, where [the end of a step](edge-ends.md#at-the-end-of-a-step) gives no other end |
| at the boundary of the faces (sheet): the faces run from one boundary edge to the other | – | [the end of a sharp Edge](edge-ends.md#at-the-boundary-of-a-sheet) |
| all around, four or more faces | end differently | two faces that were not neighbors at the vertex become neighbors: one point per three faces, between two points a new edge that is the intersection of the offsets of the two new neighbors (decomposition of the cycle into triangles, k − 2 points and k − 3 new edges for k faces) |
| all around, three faces | end differently | `VertexSplits` (three faces have one common point, or their intersection curves are not the ones that belong together) |

**The point of three faces.** Where three faces of the cycle follow each other, it is the end of the corner of the middle one. For any other three, and where that corner has no point, it is the point at the three distances found by Newton from the middle of the node: the centroid of the vertices of its gap, the vertex itself where no gap draws it. The first step from there is the common point of the three tangent planes at the feet of the middle, which a vertex of a gap, where the faces beside it touch, does not give (principle 4 of [delete-and-patch.md](delete-and-patch.md)). Where two of the three are neighbors in the cycle, the point lies on the new edge between them. A new edge that is a branch has its parameter there from the foot of the point; an edge that keeps its image (neither of its faces moves, as around every gap of a patch) has it from the corner that found the point, and for a point found at the three distances from its foot on the image (`LiftedCurve::foot_of`, `split::placed_on_images`), where the point lies on it within the tolerance of the vertex (a round whose end ran over a corner of its support: the bottom, the front and the wall of report 2026-12-11-165340 do not follow each other around the round and meet on the edge between the front and the wall, which stays).

**Which decomposition.** For k faces there are several. The one that applies is the one in which no face is turned inside out at the vertex: its corner runs from the arriving edge via the new edges to the leaving one, without folding over. This is the rule of the winding number (w ≥ 1), read at the vertex. Where several fulfill it, the one applies in which no face folds back (next paragraph). If no decomposition fulfills it, or several that turn alike (saddle), it is `VertexSplits`. The arriving and the leaving edge count over their whole length, each from the place of its other end (from its middle where it ends at the vertex with both ends), and where both come from one other vertex they follow each other there as they do at the vertex, the corner being the whole loop of a triangle: a decomposition that brings an edge back turned around, between the same two faces but running the other way, folds the corners of those two faces over wherever along the two edges they cross, also far from the vertex (the node of an edge that collapsed between two corners lies a whole edge away from the points of the right decomposition).

**Two decompositions at two tangent pairs.** At a Vertex where the faces A, B and the faces C, D are each nearly tangent (the joint of a twisted sweep between a line and an arc, on the Edge that runs along the path), the offsets of C and D cross at an angle of about 10⁻⁴, and their new Edge ends up to a millimetre beside the Edge between A and B. Both decompositions then can pass the test above: in the wrong one the new Edge runs back beside an Edge of each of its two faces and leaves a sliver of the face between the two, a few micrometres wide, which crosses nothing. What tells them apart is how much the corners turn. Over the new points the paths of all faces together turn by a half turn twice more in the wrong one, once for each face of the new Edge, and a saddle turns alike in both:

| How much the paths of one decomposition turn more than those of the other | Decomposition |
|---|---|
| more than a half turn | the one that turns less |
| at most a half turn | none: a saddle |

**A point on a shallow crossing.** A point of three faces lies on the new Edge between two of them within the tolerances of both, divided by the sine of the angle between the two faces there, and at most within the largest local tolerance (10⁻³ mm): a point and a curve that both lie on two nearly tangent faces to 10⁻⁸ mm can be 10⁻⁴ mm apart across the curve. The tolerance of the new Vertex covers the distance found.

| Case | Faces in the cycle | Decomposition |
|---|---|---|
| 201929: fillet that runs out in a tangent end (width 0) | bottom, A, fillet, B | A–B become neighbors: the fillet ends in Q with a tip, from Q to the bottom runs the edge A–B. The other one (fillet to the bottom) intersects the two edges of the fillet before the bottom: folded over |
| vertex with four walls whose offsets do not meet in one point | four | the diagonal whose edge runs the right way round in all four faces |

**The new edge between two points.** It runs between two faces that were no neighbours, along the intersection of their offsets. What the normals of the two offsets at its points tell, over the distance between them and within the tolerance:

| Normals at the two points | New edge |
|---|---|
| cross at one or both | the branch from the point where they cross more steeply, straight on through the one where they are parallel |
| parallel at both, the offsets facing one side | straight in the parameter plane of the one offset, held by the other within the tolerance of the edge: beside a touch the two lie on each other between the points, and no branch tells the edge. Otherwise the vertex does not split so |
| parallel at both, the offsets facing each other | none: the vertex does not split so |

**Built:** the plan of a vertex with several points for the two new rows, the new edge as the intersection of two offsets with a known start point, the names of the new edges and vertices. Measured (release, native): 201929 builds with 12 faces in 285 ms (above the goal of 200 ms).

**A vertex of two tangent pairs on a sharp edge (the crease of the SubD pebble, measured 2026-12-07; built: the extension of the Surfaces of the cells reaches the feet, see [nurbs-extension.md](nurbs-extension.md)).** Four faces meet at the vertex in two pairs, each pair tangent across a smooth edge that ends on the crease, the crease running on between the pairs: the faces A, B (tangent) and C, D (tangent), the crease edges A|D and B|C. Their offsets by one distance are two smooth surfaces that meet in one curve, the new crease; the image of the smooth edge of A and B ends on it in the point P_a, that of C and D in P_b. The corners of A and B end in P_a, those of C and D in P_b; where P_a and P_b coincide within the tolerance of the vertex the vertex is one point, as before. Otherwise the rule of the closed fan holds without a new case: four faces, two points, one new edge between them, the intersection of the offsets of the two faces that become neighbours; it is above the minimum size where the points are 1.5·10⁻³ mm apart, as at the pebble (Vertex 123: P_a = (−4.45612, 4.39508, −1.16518), P_b = (−4.45763, 4.39492, −1.16518), the cut pebble hollowed by 0.8 mm). The code builds this at seven of the eight Vertices of the pebble whose fan it splits. At the eighth the corners of two of the four faces (one of each pair, adjacent in the fan) have no point, because the first point of the image of the smooth edge has no foot on the face beyond the crease (`LiftedCurve::reaching`, `SolveError::Unheld`): the Surface of that face has no extension beside its box ([nurbs-extension.md](nurbs-extension.md)). The two triples of faces that contain a pair of tangent faces and whose corner is missing then get their point from the three distances, which is ambiguous within the zone of the touch of the pair (1.5·10⁻³ mm is within it): one of them found P_a for the triple whose point is P_b, and neither of the two triangulations of the fan passes the test of its points on the sides. So the vertex is not mis-classified and no rule is missing from this document; what is missing is the foot of a point beside a face whose Surface does not reach. With the extension of every NURBS side limited to one width of its direction (a prototype), and now with the reach of rule B of [nurbs-extension.md](nurbs-extension.md), the hollow builds: 217 Faces, 217.45 mm³; the mesh of its Faces encloses 217.30 mm³ by a column integration, and every point of its Faces lies on the pebble or 0.8 mm inside it, within 0.01 mm. A triple that contains a pair of tangent faces has its point where the image of their smooth edge reaches the offset of the third face (the row "a smooth edge between them" of the table "The vertex at a tangent end"); `triples` asks the three distances for it where the corner has no point, but the image reaching the third face needs the same foot, so asking for it would not help without the extension.

**The side at such a corner.** The side Face over a boundary Edge or a smooth Edge at a step is the Surface that the normals sweep between the two offsets ([ruled-side.md](ruled-side.md)), and what closes it at a Vertex is told by [edge-ends.md](edge-ends.md). Until 2026-12-24 it was the Surface between the two images by equal shares of their ranges (rule (b) of 2026-11-27), which leaned towards the ends of its images; [what it replaces](edge-ends.md#what-it-replaces) says what was wrong with it.

This is a part of the rebuild that report 222920 demands ("should use the same algo altogether"): a boundary Edge is a step between the two positions of the same Face (tangent, different distances), and the sides of both, and what ends them, have one definition. The row "gap at the boundary of a sheet, or at a step" of the table of gaps is open. At r = t (222920 itself) the round then vanishes as in the hollow, because less than the minimum feature size remains of its radius.

## Faces that vanish

### When the entire inner offset disappears

Consider a closed wall periodic in both parameters, cut by one planar opening. The wall is the full Surface continued to the new intersection with that plane. If the inward offset folds, the fold alone does not determine whether another piece can still enclose a cavity. An exposed point of an inner wall at thickness d must be at least d from every point of the base Surface and must lie in the retained half-space.

Enclose the signed offset over a parameter rectangle by adding the scaled normal cone to the box of the base. Test the whole period in each direction, starting span by span. A spatial tree indexes points of the base as possible witnesses. Their density affects the chance of finding a proof. The proof covers complete rectangles.

| Position of the offset box | Decision |
|---|---|
| Entirely on the discarded side of the opening plane beyond tolerance | Discard this rectangle |
| Every corner strictly closer than d minus tolerance to the same witness | Discard this rectangle by convexity of the ball |
| Neither test succeeds and subdivision remains | Quarter the parameter rectangle and check every child |
| An undecided rectangle remains at the work limit | Preserve the offset failure |

Only if all rectangles are discarded is the inner solid empty. In [the cut ring](../kernel/parts/bugs/a-trimmed-ring-has-no-exposed-inner-offset-below-the-opening.test.toml) the 2 mm inward wall leaves no cavity. The Shell feature keeps the input solid and reports insufficient room. The 0.1 mm inward wall still encloses a cavity.

A two-sided Face between a round and a plane can vanish even when the adjacent Edges do not collapse. The plane can remain at an opening or move inward with the round. The side of the original contact is measured against the original plane. Both displaced Edges must lie strictly beyond the **displaced** plane. The normal cone must also exclude both directions of the plane normal so the height cannot have an interior extremum. Otherwise the ordinary corner and Loop checks still decide.

Once the plane has passed the whole Face, the two Edges yield one intersection between the round and the plane. Both sides retreat to it. In the [rounded slot](../kernel/parts/bugs/a-moving-floor-passes-the-lens-at-the-end-of-a-rounded-slot.test.toml) the inner floor passes the end Face between 1.76 and 1.77 mm. The change removes one inner Face and preserves the opening and both references of the following Fillet.

At a smooth opening the steps sweep the free boundary of the sheet of walls. When the inward offset reaches the common radius of circular rounds between planar walls, Hollow can use [the limiting sheet of centres](blend-removal.md#offsetting-through-the-centres) shared with Thicken. Each circular section on the rim ends in a Point. Greater thickness continues from the sharp sheet.

On a twisted sweep a skew cut through a rolling band can leave distinct endpoints on its spine. Thicken offsets the remaining walls, knits their shared spine intervals and closes the skew sections with ruled sides. In 222920 the six inner rounds disappear at 2 mm. The resulting solid has 42 Faces, 90 Edges and 48 Vertices. At 2.01 mm the continuation of the sharp sheet still encounters a split Vertex.

Signed off and built on 2026-11-26 (module `skin/gap` in the kernel). The occasion are the bug reports 2026-11-26-213351 (hollow 12 mm, `Collapses`), -213448 (hollow 4 mm, `SurfaceEnds`) and -221452 (hollow 2.1 mm on a twisted sweep, `SurfaceEnds`): all three hollows should build, and in all of them a face has no room inside. For faces with one loop the section replaces open point 1. The band between two rings was added on 2026-12-10 for Move Face (report 2026-12-09-184437), with the one rule that the principle below states for every gap.

In the plane, a piece of a contour whose offset keeps no length fails the wall of a thin feature (`WallTooThick`) instead of vanishing; this rule, built once in the offset of a chain of curves, would replace that failure there ([thin-features.md](thin-features.md), "Open points").

**Principle.** *A Face whose image keeps no region drops out, and the Faces beside it meet where their images cut: each grows over the gap on its image until it meets the others. The gap is drawn together to where they meet, and what they meet in is found as for any sharp Edge and any Vertex: two Faces are neighbours along the branch of the intersection of their images there, sought beside the places where they met the Face before; three meet in a point; where more meet, the rule of [Vertices that split](#vertices-that-split) decides (no Face turned inside out). A Face that meets only itself across the gap covers it on its image, and its Loop there drops out. Where the Faces beside do not meet, the gap is not closed, and the operation fails with what showed it.* This is the row "turned inside out" of the winding number (w ≤ 0 drops out, the neighbors meet directly), as a computation. What the gap is drawn together to follows from its shape; every row is the same rule:

| The gap | Faces beside | Drawn together to | Built |
|---|---|---|---|
| a disc: a Face of one Loop, or Faces that are a disc together, with k ≥ 3 Faces in the cycle around it | k | a **node**: the point the k Faces meet in, or the points of a decomposition of the cycle into triangles, k − 2 points and k − 3 new Edges, the tree of new Edges dual to the decomposition | yes (table below) |
| a band between two rings: a Face of two Loops, each one ring Edge (an Edge without Vertices), with a Face A across the one and a Face B ≠ A across the other, whose images cut where the band was | 2 | a **ring**: A and B become neighbours along one ring Edge, the branch of the intersection of their images. It is sought beside the places of each ring of the band, in the plane across the ring there, as the points of a sharp Edge are ([Edges from their neighborhood](#edges-from-their-neighborhood)), and followed once around from the place nearest the middle of the ring of the lower ID, whose ID it keeps | yes: report 2026-12-09-184437, the chamfer of a bore when the top moves up past it |
| a lens: a Face of one Loop of two sides between the same two corners, with a Face A across the one and a Face B ≠ A across the other (the cap of a column where a ball cut it beside its start). A corner is a Vertex that carries shape; a side is the run of Edges between two corners, joined at Vertices that carry no shape (below) | 2 | the band between two rings with Vertices on it: A and B become neighbours along one Edge between the two corners, which stay, found as for the band beside the places of the Edge of the lowest ID of each side; every other Edge of a side is drawn to a point; a Vertex that then carries no shape goes, its two Edges merged into one (`merge_edges_at`) | yes: Delete and Patch of that cap, 2026-12-10 (the plan of the Move Face reports). In an offset a lens is a gap only where its Surface is turned inside out everywhere: the round that closes in a point at both its ends, offset by its radius or more. Its corners are touches of A and B ([A sharp Edge that ends in a touch](local-face-operations.md#edges-from-the-images-of-their-points)) |
| the same band, where the images of A and B do not meet where it was (no intersection within the reach of the gap that lies beyond both rings, on the side of each away from its Face; a Face that goes less far than the other, over an Edge at which their images do not part, is met on either side of its ring: the opened Face beside a round, which the image of the side cuts), or A = B; a Face of one ring (the wall of a through hole moved towards its axis by its radius or more: the top and the bottom are parallel; a peg thinner than 2t; a ball on the side of a column) | 1 per ring | nothing: each ring closes on the Face across it, whose Loop there drops out. That Face covers the side of the ring away from it where that side is a disc of its Surface (`disc_loops`), and the hole closes; where it is none and the Face has no Loop left (a plane inside its ring), it keeps no region and drops out in turn; where it is none and the Face keeps a Loop, the gap is not closed and the operation fails with what showed it. Where every Face drops out nothing is left of a solid; a shell of the image turned against the shell it comes from is nothing ([local-face-operations.md](local-face-operations.md#rings-that-close)) | yes, 2026-12-10, with the decision as an intersection of the two images over their reaches |
| the same band, where the images of A and B lie on each other where it was: its two rings have come to lie on each other (the top of a column moved down onto its bottom; the underside of a flange moved down onto the flange below the neck; the top of a boss moved down into the top of the plate) | 1 per ring, or 2 | by the sides A and B face there. **Opposite sides:** the two enclose nothing between them, a solid thinner than the resolution, which has no interior: as where they have passed each other, each ring closes on the Face across it (the row above), and what follows from that follows here (a column is gone; two flanges are two shells lying on each other, which the Boolean combines, see [the shells of the image](local-face-operations.md#the-shells-of-the-image-are-combined-by-the-boolean)). **The same side:** A and B go on as one Face across the ring; the ring Edge between them is no branch of an intersection, the plan fails with the error that showed the band, and the solid is taken by its features, where the Boolean merges the two | opposite sides: yes, 2026-12-11 (report 2026-12-11-123747, the end of a column standing in a ball moved in by exactly its length); the same side: by features |
| a band whose Loops have several Edges, or several Faces across a Loop | p + q | a ring of new Edges between the p Faces across the one Loop and the q across the other, with the points where three images meet along it | no: it needs those points in their order along the ring, the rule of Vertices for a ring. It fails with the error that showed the gap |

**The Edge drawn over a lens or a band runs between its corners wherever its branch goes.** The places beside the two sides of a lens (or the two rings of a band) only find where the branch of A and B is followed from; between the two corners the branch may run far beyond the boxes of the Faces as they are: the hidden arc of the rim of a column whose end a ball covers runs 200° around the end, while the lens of the ball is a small cap (fuzz layout 1/16, 1/13). Where both images are analytic, so that each is its Surface wherever that has points, the branch is followed over their whole Surfaces within the model space (`drawn_region`); otherwise within their regions as for any Edge. Where every Face at a Vertex has the same image (distance 0, the patch inside a decomposition), each new Edge runs through the image of the Vertex: an image Edge at the parameter of its old end, a branch at the foot of the image, within the tolerances, or the plan fails with `EdgeLost` (it never holds a Vertex whose Edges end elsewhere).

**A Face of the image bounds its region as before.** The plan sees the Loops of a Face that keep their Lanes; where Edges of a gap are drawn together, the Loops are seen as they are built (`unwound`, after the skin and after a patch is built): the windings of the Loops of a Face around its Surface, in sum, along a direction no pole closes, are those of the Face before (a closed curve keeps its turns while it moves on the Surface), and on a Surface without a pole it has no more outer Loops, no more holes and no more Loops that enclose nothing than before (a Loop keeps the Face on its left; one may close and vanish, none turns into the other kind). Where an image does not, the skin or the patch fails with `LoopsPass`: the side of a column that starts in a ball, left open below where the ball is taken away, would wind around its cylinder (2/182); the end of a column whose side moves in past its axis would bound the disc inside the ball from the other side, or along one arc twice (1/98).

### An opening that cuts the inner cap

If the plane of the opening and the opposite cap are oblique, advancing the cap can put part of its rim beyond the opening while the rest of the cavity still has positive depth. In the [rounded Loft with oblique ends](../kernel/parts/bugs/hollow-a-loft-until-the-inner-cap-cuts-the-opening.test.toml) the boundary of the inner cap passes about 2.52 mm beyond the opening at a wall thickness of 20 mm. The [cut by the inner plane](local-face-operations.md#an-inward-cap-that-crosses-the-opposite-rim) keeps just the material side of that plane in the cavity tool. The difference leaves one solid, including the region where no cavity reaches the opening.

### A lens that passes the opening

A round can leave a narrow Face between its smooth contact and a planar opening. As the wall grows inward the whole offset of that Face can move through the plane. Looking for a corner on the displaced Face then fails even though the round itself intersects the plane.

| Condition in order | Action |
|---|---|
| The Face lacks a single simple Loop of two Lanes with distinct corners, or the partners are not a stationary plane and a smooth contact on a round with the same inward offset | Keep the ordinary plan |
| The original contact midpoint is not strictly on the material side, or the normal cone over the Face includes either direction normal to the plane | Keep the ordinary plan |
| Either boundary on the displaced Surface lacks a strict clearance bound on the outside of the plane | Keep the ordinary plan |
| Both boundaries clear the opening | Remove the lens and intersect the round with the plane on the [inside of both boundaries](local-face-operations.md) |

On a regular parallel Surface an interior extremum of height requires a normal parallel to the plane normal. Excluding both directions leaves only boundary extrema. Lift each carried PCurve onto the offset Surface and bound its projection onto the outward normal over each span. The lower bound must exceed the plane height by more than the Edge tolerance and the plan deviation together. A sample can rule out clearance. Only a bound can establish it. Bisect undecided spans up to `PLANE_HALVINGS` levels. Each boundary needs a list of span ends and a recursion stack bounded by that depth. Each visited interval costs one projected extent and at most one sample.

At an end where the two remaining Faces already meet, two Edges can now divide a single intersection with no fixed station. When both corners describe the same pair of intervals and one Edge is drawn across the gap, use the station proposed by the Face with the smaller ID. Both Curves must contain the Point within tolerance.

The [rounded Loft](../kernel/parts/bugs/hollow-a-rounded-loft-past-a-lens-at-the-opening.test.toml) loses one Face and one Edge between wall thicknesses of 2.665 and 2.666 mm. Its wall volume increases through that change and up to 11 mm.

**Vertices that carry no shape.** A Vertex at which exactly two Edges meet, both between the same two Faces, is no corner of either Face (`VertexRef::carries_no_shape`): only those two Faces meet there, and the Vertex splits the run of Edges along which they meet, e.g. where the circle in which a plane cuts a sphere runs through a pole of the sphere, which no curve in the parameter plane of the sphere passes (the Boolean splits the circle there). Such a Vertex is no topology the skin has to keep, so it changes no decision of the gaps: a side of a lens runs through it (row above), and an Edge that collapses at it, because a Vertex of the Faces has moved along the run past it, is **drawn to a point** with it (`Gaps::with_drawn`): the Edge goes, its two Vertices are one node, and the Edge beyond runs on from the Vertex that moved. No Face vanishes for it; before this rule the skin took such a collapse for Faces that keep no region and drew both Faces of the run into a gap, which left a Loop of the Face beside without an Edge. The skin adds no such Vertex where a run comes to pass a pole: a curve in the parameter plane that would run on past a pole leaves the domain of its Surface, and the plan fails with `EdgeLost` (`Surface::holds_pcurve`), so that the offset of the solid takes it by its pieces.

When a face keeps no region:

| The face | how recognized | Example |
|---|---|---|
| its surface is turned inside out everywhere by its distance, or what remains of the radius is no longer a surface at the linear resolution (below the minimum feature size, 10 resolutions = 10⁻⁴ mm, `Principal::radius_clears`) | before all points, on the surface over the box of the face and of what its image grows by beyond the edges at which the images part (`used_up`): cylinder, sphere and cone, offset toward the axis (a cone past it at the widest place it reaches), torus toward the middle circle of its tube or toward its axis (the inner half of a ring, a lemon), round toward the centers of its balls | round r = 3 at wall 4 (213448), rounds r = 2 at wall 2.1, 2 and 1.9999 (221452) |
| each of its edges has run past the corner opposite: no point at which two of its new edges cross lies on its side of all the others (`keeps_no_region`; the points are told apart below) | when one of its edges collapses, for faces with three to five edges | corner piece of a top face next to a foot round (213351), band of a chamfer that is narrower than its neighbors grow |
| its Loops have passed each other everywhere: no point of a Loop lies on the side of another Loop it lay on before (`loop_sides`) | for every Face of several Loops once its plan is made: the start and the middle of every Lane of a Loop against every other Loop on the image, by its side seen from the nearest point of that Loop, against the sum of the tolerances of the two Edges (table below) | the band of a chamfer of a bore whose top moves up past it (184437), the wall of a short cylinder whose two circles move past each other |

A Face whose image is inside out over all of the Face is not used up yet: beyond an Edge at which the images part its image grows, and a cone is wider there. A bore of radius 3.3 whose lower end has a chamfer of 0.75, with walls of 6.7: over the chamfer the image of the cone is gone from 5.73 on, but beyond the Edge to the bottom it is there up to 9.78, and leaves a conical dimple of radius 1.275 in the image of the bottom. A cylinder has the same radius everywhere, so it is asked over the Face alone.

The region a Face keeps has a corner wherever its boundary passes from one new Edge to another, so the points to ask for are those at which two of the new Edges cross:

| The point | Where the Face keeps a region at it |
|---|---|
| the corner of two neighbors | the Edges beside it still end there, as before the move |
| a crossing of two Edges that were no neighbors | the Edges between them are gone at that end. An arc and its chord whose short neighbors have both collapsed cross twice, and no corner of the old Loop lies between them: the end of a bar beside its rounds ([a round over a cut segment](../kernel/parts/bugs/hollow-behind-a-round-over-the-chord-of-a-cut-segment.test.toml) hollowed by 1, 538.631861 mm³ by integration) |

A point is judged by the nearest place of each other Edge. Where one Edge turns by more than half a turn around the region, as in a crescent, no point may be found, and the Face counts as gone although it keeps a region. 48 hollowed crescents with arcs of 104 to 252 degrees were all refused with `Collapses`: the Faces around such a gap meet in no point. That is measured, not proven.

| The points of the Loops on the image | The Face |
|---|---|
| each on the side of every other Loop it lay on before | keeps its region |
| none on that side: each on the other side, or on the other Loop within the tolerances (`Within`: a band of no width is no region), and the Loops do not cross between the points | keeps no region: it drops out |
| some on that side and some not; or none on that side while the Loops cross between the points | its Loops cross: it keeps a region they do not bound. `LoopsPass` with the Face, as before |

**Rings on a periodic Surface.** A chord between Loops can pass through the back of a curved wall. Its projection into the tangent plane can point to different sides when the starting point of a closed Edge changes. Where the offset retains the Surface parameters and facing, first unroll the PCurves of each Loop in Lane order. Compare the boxes before and after the move in the parameter perpendicular to the winding.

| Winding and coverage | Side test |
|---|---|
| Both Loops keep opposite single turns about the same axis and the combined strips stay disjoint across all periods | The Loops keep their sides |
| The strips touch or overlap, or their boxes are unavailable | Compare individual places |
| A winding changes, the axes differ or the Surface parameters change | Compare individual places |

The [outer wall](../kernel/parts/bugs/hollow-the-outside-of-a-trimmed-periodic-ring.test.toml) and the [inner wall](../kernel/parts/bugs/hollow-the-inside-of-a-trimmed-periodic-ring.test.toml) of a trimmed ring retain both openings even when the new Edges start across the ring from the old ones.

**"None" is confirmed by the curves.** The points are the start and the middle of every Lane, so "none on that side" says that the Loops have passed each other at those places; between them they may still cross, and a Face dropped there would take a piece of the solid with it without an error: the start of a column that ends in a ball, moved in until it crosses the ring in which the side leaves the sphere, leaves a sliver of the column outside the ball, while the start and the middle of both rings of the side have passed each other (random layout 2/26; the ball alone was returned). So before a Face drops out by this row, the new curves of the Lanes of its different Loops are intersected within the sum of their tolerances (`skin::lanes_cross`): a point where two cross is a crossing of the Loops, a touch or a stretch along which they lie on each other is not (there the Loops lie on each other within the tolerances), and an intersection that fails counts as a crossing, since the Loops are then not known to have passed. Cost: one intersection of two curves per pair of Lanes of different Loops, only for a Face none of whose points kept its side, which is a Face about to vanish. "Each on its side" is not confirmed here: a crossing between the points of Loops that are kept is found on the Face once it is built, where the offset reads the solid by its pieces ([local-face-operations.md](local-face-operations.md#the-solid-taken-by-its-features), "A skin holds only where the Loops of each of its Faces bound a region").

**Two Vertices that meet and are gone** (signed off on 2026-12-11 by delegation of the user, in this form after the first draft read only a Face that is the lens; built in `skin` and `skin/gap`). The occasion is the largest class of sharp failures of the random layouts (about 90 cases of seed 1: 1/33, 1/98, 1/105, 1/115, 1/134, 1/135, 1/195): a column whose rim crosses a ball, so that the part of the column outside the ball beside its end is a wedge of three Faces, the End, the Side and the sphere (or, in a piece, the cap on it), with three Edges between the same two Vertices V and W, each the point of all three Faces. Moving the End changes the topology by one generic event: V and W run together on the circle of the End and pass, and beyond that the three images have no point near either (before this rule `VertexSplits`, `EdgeLost` or `SurfaceEnds`, before anything asked which Face keeps a region). The End moved in until its circle lies inside the ball leaves nothing of the wedge (the general case is the ball alone, 1/98 End −13.939); moved out until its circle leaves the ball, the wedge becomes a stub, the Side a band between two rings, the End a disc and the sphere one ring (1/98 End 34.479).

*Rule: where the images of the Faces at a Vertex have no point near it, and another Vertex of the same three Faces, joined to it by Edges, has none either, and every Face at the two has a Loop of exactly two sides between them, the two have met and are gone. Every Edge between them closes on itself: a ring on the closed branch of the intersection of the images of its two Faces; where that intersection has no branch there (no point of it beside the old Edge), the ring is empty. Before, each side of such a Loop lay either on the Face's side of the curve of the other side (the corner is convex: the Face is what lies on its side of both, a lens) or away from it (the corner is reflex: the Face is what lies on its side of either, the Surface around a lens-shaped hole). A ring bounds the Face after the event where it lies on the side of the other ring on which its side of the Loop lay before; a ring that changed side, and an empty ring, bounds nothing of the Face and drops out of it. Against an empty ring no place has changed side.* What the Face keeps follows:

| The sides lay before | ring a | ring b | The Face |
|---|---|---|---|
| on the Face's side of each other (lens) | bounds | bounds | keeps both, two Loops of one ring each (the End of a column through whose middle a ball pokes) |
| lens | bounds | does not | keeps a alone (the End of the stub, a disc) |
| lens | does not | does not | keeps no region: a gap of the next plan (the wedge whose End moved into the ball) |
| away from the Face (around a hole) | does not | bounds | keeps b alone (the sphere around the stub keeps the ring of the Side) |
| around a hole | does not | does not | covers the hole: the Loop is gone from it (the sphere closes over the wedge that vanished) |
| around a hole | bounds | bounds | would be in two parts: not closed, fails with what showed the pair |
| any | some places of a ring kept their side, some changed | | `LoopsPass`, as for every Face whose Loops cross |

An Edge whose ring both its Faces drop is gone; one that one Face drops and the other keeps is not closed and fails with what showed the pair. A Face that keeps no region is a gap like any other ([the rings that close](local-face-operations.md#rings-that-close)); a ring between two Faces that go in the same round goes with them, whatever the order of the Faces. A ring of a met pair that would have to close on a Face that stays is not built: the topology of its Surface beside it would be read by the old arc, not by the ring, and the plan fails with what showed the pair.

**How the side of a ring is read.** By places on the ring, its new curve at `EDGE_PLACES` parts, against the other ring on the image Surface of the Face (`side_of`, as the places of `loop_sides`); "before" is the side of the middle of the old arc against the other old arc on the Surface of the Face. A place within the tolerances of the other ring, before or after, lies on neither side and is read as a crossing (`LoopsPass`); so are two sides that lay before one on the Face's side of the other and the other away from it, which is no corner of one kind, and a Loop that winds around its Surface along a direction no pole closes (the Side of a column between a wedge at its start and the rim of its end), which bounds neither a lens nor a hole: the rule does not read it, and the skin fails with `LoopsPass`. A Loop around a pole of a sphere bounds a disc and is read as one that does not wind. A ring read as bounding nothing is confirmed by the curves as "none" above: its curve intersected with that of the other ring (`lanes_cross`), a crossing is `LoopsPass`. Where the Face has other Loops, they and the rings it keeps are read against each other as for every Face of several Loops, and must each keep their side; otherwise `LoopsPass`. The cause that shows the pair is `VertexSplits` of the Vertex of the lower ID: the failure the plan gave before at the Vertices that have no point.

| The event (a ball and a column, the wedge of End, Side and sphere) | The lens Faces (End, Side; the cap in a piece) | The sphere around the hole (the whole solid) | Result |
|---|---|---|---|
| the End moved in until its circle lies in the ball | End, Side, cap: no ring bounds, no region | no ring bounds: covers the hole | the whole solid: the ball; a piece of the wedge: nothing left |
| the End moved out until its circle leaves the ball | End: the ring of the rim bounds, the ring on the sphere does not; Side: both; cap: the ring of the Side | the ring of the Side bounds, the ring of the End does not | the stub: the Edge End–sphere goes, the End is a disc, the Side a band, the sphere keeps the ring of the Side |
| the stub whose End is moved in across the ring where the Side leaves the sphere (a wedge born) | – | – | not this rule: no Vertices meet, two are born; the piece taken deeper ([local-face-operations.md](local-face-operations.md#the-solid-taken-by-its-features), "Where the cap of a feature lies") |

**Two Vertices that meet where not every Edge runs between them** (`met_with` in `skin/vertex`). A bottom, the end plane and the side of a leaning tube meet at both ends of the line in which the bottom cuts the end plane. Inwards the tube moves faster along the end plane than the bottom, the line gets shorter, and from a thickness on it is gone: the tube ends in a whole ring, and the bottom ends before it. As above both Vertices have the same three Faces and no point of their images near them. Each has one Edge per pair of Faces, and per pair the two Edges are either one, which runs between the Vertices, or two that lead away.

*Rule: an Edge between the two is gone where its new curve lies on the other side of the image of the third Face than the Edge lay of that Face, or where it has no new curve. The one Edge that is gone is drawn to a point, like one that collapses between two corners. The fan around that node holds the third Face twice; joined to itself it parts the other two, and with that every other Edge runs on.* The new curve crosses the image of the third Face nowhere near, or the Vertices would have a point, so all of it lies on one side.

| Edges between the two Vertices | Gone of them | Result |
|---|---|---|
| all three | – | the table of the rings above |
| two (the line and the end curve of the tube) | one | it goes; the other closes to a ring; the two Edges of the third pair become one |
| two, and the Face between them is a lens | both | it keeps no region and is a gap: the other two Faces meet in one Edge across it |
| two, and that Face lies around them, about a hole | both | refused: it would close over the hole, and the other two Faces would leave it, a solid of their own |
| two | none | refused: the Face between them would be bounded by both, and the third Face would be in two parts |
| one | it | it goes; the two Edges of each other pair become one |
| one | not | refused: a line that is still there has ends |
| any | not told: a place of a new curve lies within the resolution and the tolerance of the Edge from the image of the third Face | refused |
| one or two, and an Edge at the two Vertices is smooth | not told: its two Faces touch along it, and a curve on the one lies on no side of the other | left to the checks that follow; a lens beside a round that has moved past the plane of an opening is found there (`passed_opening` in `skin/moving`) |
| none | – | refused: nothing shows that the two Vertices belong together |
| two other Vertices could have met this one | – | refused: which one is not told |

What is refused fails with one of the two Vertices, with `VertexEnds` and the distance at which it went where the way tells it ([The point of a Vertex whose offsets meet more than once](#the-point-of-a-vertex-whose-offsets-meet-more-than-once)), otherwise with `VertexSplits`, and so does a node whose fan does not split. A lens is refused as well where only its own Face moves, out past the Edge its two neighbours would meet in: how far they are searched beyond themselves is told by how far they move, which is nothing there.

Two Edges that run on into each other become one only where their Curves are one: Lines, Circles, and Curves with equal values, as two parts of one ellipse have. The offset of a tube along a curved profile has no closed form; its intersection with the bottom is followed and fitted once per Edge, each from its own place, and the two fits agree within their tolerance and not in their values. The merge leaves such Curves apart, since every operation that merges Edges would else have to join fitted data. So a smooth Vertex stays between the two Edges there. The Body is valid with it, and a Fillet or a cut runs over it. To lose it, the plan has to follow one branch for both Edges, as they are two parts of the same intersection of the same two offsets, and give both that one Curve; the merge then joins them as it does the ellipse.

The Edges that run on pass the place where the Edge was that is gone, on the third Face, of which it was no Edge. So a Face that lies around a closed gap twice holds the feet of the Edges of the gap (`held_across` in `skin/split`); its offset, and the branches followed on it, would else end short of the point in which they join. Its reach around the gap holds the points beside the ends of its own Edges too: where two Faces meet at a small angle these move farther than either Face does.

The sense of the loop is no good for this: a face that shrinks through a point comes out again point-mirrored, with the same sense and every edge backward.

**A Loop turns as it did.** The sense of a Loop tells something else: on which side of it its Face lies. A Loop that does not wind around its Surface runs around what it encloses in the parameter plane one way, and its image runs the same way, the other way where the image faces the other side of its Surface (`skin::turn_of`: the sign of the area enclosed by the chords between five places of each Lane, each curve moved by whole periods to begin where the one before ends; a jump that is left is the side of the parameter plane at a pole and a chord like the others). An image that turns against that bounds what was not the Face: the skin fails with `LoopsPass` and the Face (`loop_sides`, before the sides of several Loops are compared, for every Loop that keeps all its Lanes). It is the check of every choice the plan makes between two arcs of a closed curve: a round whose end Face moves far along it is cut by the plane in a closed curve around its tube, and the image of the middle of the old end, sought in the plane across the old Edge, lies on the arc outside the round, so that the round became the rest of its tube, a valid solid of another shape (sweep of a ball and a column, the start moved in by 17 and 19 with the round between sphere and side). A Loop that winds, one that encloses no area at the resolution of its parameters, and one that loses Lanes to a gap have no turn to compare.

**Reach at the node.** Around a gap a face reaches over itself and the gap next to it, no further: its box in its parameter plane with the foot points of the vertices of the node, or at a ring with the foot points of the places of the ring of the band across from it, plus the room of the longest distance. Each foot point is sought from the boundary of the face beside the gap (the end of the corner of the face nearer to the vertex, or the place of the face's own ring nearest to the place across) and, on a periodic surface, taken in the turn of that place: the gap lies beyond the boundary of the face, not on the side of its box, and a face around most of a turn (the side of a column out of which a bar is deleted) has the gap in the rest of the turn. A reach, like the region over which a face is offset, that covers a period of its surface in a direction holds every place in that direction: such a region is one period about the middle of what it holds, and a place half a period from that middle lies at both of its ends. The surfaces of the faces at the two ends of a long gap can meet once more far away (221452: the two end faces of the sweep and a side 30 to 70 mm beside the part); such a point is not one of the node.

**The skin at distance 0** is the patch of Delete Face ([delete-and-patch.md](delete-and-patch.md)): the deleted faces are given as the gaps. For it, three rules of the skin were stated so that they hold at distance 0 as well (2026-11-28): an image at distance 0 is the edge itself; a corner across a gap whose two edges both keep an image ends where each, run on along its curve, reaches the face beyond the other; and two faces that become neighbours at a split are tangent at an end of their new edge where their normals are parallel within the tolerance of the edge over its length, and meet in a point only where its two ends are one. Every offset builds the same shapes as before. The reach at the node blocks patches whose faces meet beyond their boxes; the proposal that replaces it is open point 1 there.

**A disc** is contracted with all edges of its loop; its vertices become one (a **node**). If faces that border each other vanish, they are together one gap with one node. Each face around the gap keeps its other edges: in its loop the edge before the gap is followed by the edge after it, that is its corner at the node. Then the plan is made anew, on the topology with the node; if something collapses there again, this repeats. An edge that collapses between two corners while each of its faces keeps a region is a gap of no face (signed off on 2026-12-11 by delegation of the user, with report 2026-12-11-165216): its vertices have passed each other, so the two faces that end at it have met, and the two faces along it meet there no more. The edge is contracted like the loop of a disc, and the same rule of the cycle decides what lies at the node.

| Gap | Faces in the cycle | in R |
|---|---|---|
| triangle: a face with three neighbors | 3 | one point of the three neighbors (213351: torus and two walls) |
| strip between two faces A and B with two ends (round, chamfer) | 4: A, end, B, end | A and B become neighbors: one point at each end, in between the edge A–B as the intersection of their offsets (213448: the sharp edge between the walls) |
| face with k neighbors, or several faces that together are a disc (three rounds with their sphere corner) | k | decomposition of the cycle into triangles, k − 2 points and k − 3 new edges |
| no decomposition in which no face is turned inside out: the neighbors do not meet (rib thinner than 2t between parallel sides) | – | the error at which the gap was recognized: `SurfaceEnds(Face)` or `Collapses(Edge)` |
| Face at the boundary of a sheet, turned inside out everywhere, tangent to the Faces beside it on one side of it | – | it drops out, and the others end at the image of the shared Edges: no gap is left ([surface-features.md](surface-features.md#offset-surface-and-thicken)) |
| any other gap at the boundary of a sheet, or a gap at a step | open | the error, as before |
| gap that is no disc and no band between two rings: a face of three or more loops, a ring of rounds around a face (several faces that are a band together), a face of two edges (a band, a lens) beside another face that vanishes (the wall of a hole and the round on its rim, together a band between the two outer rings; a band and the face with corners across one of its rings). The two edges of a face of two edges stay, each with a face of the skin across it, so neither the face of two edges nor the face beside it becomes a gap once the other is one, in either order | several cycles | open: the error, as before |
| face that is turned inside out only in part (spline with a tight arc, cone beyond its apex) | – | open: `SurfaceEnds`, as before |
| edge between two corners that collapses while each of its faces keeps a region (a face tilted until it cuts off a corner of a block: the two faces at the ends of the edge become neighbors in place of the two along it) | 4, or more where further faces end at its two vertices | the edge alone is the gap (`Gaps::with_collapsed`): its two vertices are one node, and the cycle around it is decomposed like any other, here into two points with the edge of the two new neighbors between them; no decomposition, or more than one: `Collapses(Edge)` |
| face that comes back because its neighbors vanish | – | open: fails at what vanishes |

**A band between two rings** keeps both its rings, drawn together into one Edge: the ring of the lower ID stays, and the Lane of B on the other ring becomes a Lane of it, against the Lane of A, as two Lanes of an Edge between two Faces run. The new Edge is sharp by the rule, whatever the two Faces were to the band: its curve is the branch of the intersection of the images of A and B through its points beside the places of the rings (above), followed once around; it has no Vertices, as the rings had none. Each of A and B holds the points beside the places of its own ring, and a point counts only within the reach of both (Reach at the node, above). Then the plan is made anew, as for a node. Where no point is found, the branch does not close, or it does not run through its point, the gap is not closed, and the plan fails with the error that showed it (`SurfaceEnds` or `LoopsPass` with the band; at distance 0 `Unclosed`).

| Band | A and B | in R |
|---|---|---|
| the chamfer of a bore whose top moves up past it (184437) | the top and the bore, perpendicular | the sharp ring Edge of the raised top and the bore |
| a ring round of radius r inward by t ≥ r, a ring chamfer that keeps no width | the two Faces the blend joined | the sharp ring Edge between their images |
| the wall of a through hole moved past its axis, a peg thinner than 2t | the top and the bottom, parallel | no point: the error that showed the gap (row of the principle) |

**Built and measured** (release, native): 213351 builds with 18 faces and 40 edges, 499,194.59 mm³, hollow in 13 ms. 213448: 23 faces, 55 edges, 186,124.83 mm³, 7 ms. 221452: 21 faces, 3,817.35 mm³, 203 ms; by hand the cavity is the sharp hexagon with incircle 2.05 over 84.4 mm, 1,229 mm³. All three are part tests with a time budget. All 674 part tests before build the same shapes; `offset/a-block-offset-into-itself-by-more-than-half-its-height` still fails with `Collapses` (parallel neighbors), but needs one round more for it.

**Open: free-form round with a small remaining radius** (221452 at 1.99 and 1.999: `EdgeLost`). Between the thickness at which the inner round still builds well (1.9: r = 0.1) and the one from which it vanishes (1.9999: r = 10⁻⁴), the round would have to be built with r = 0.01 or 0.001. This fails at the points of its sharp edges at the ends: they are searched in the planes across the old edge ([Edges from their neighborhood](#edges-from-their-neighborhood)), and the new edge is an arc of radius 0.01 around the center curve, which these planes no longer hit on a curved and twisted sweep after 1.99 mm of travel (the center curve deviates further there than the arc is large). A continuation in the distance at the point problem does not help, because there is no solution in these planes. It needs the sharp edge from vertex to vertex: its ends are points of three faces that exist, and the edge is the branch between them (open point 4 in the rules of Vertex, Edge and Face). On the analytic round (213448) the inner round builds at 2.95, 2.99 and 2.999 with r = 0.05, 0.01 and 0.001 (24 faces) and vanishes at 2.9999 (23 faces).

## Extension of the loft

Signed off on 2026-11-25, built on 2026-11-26 with the deviation below.

The occasion is the bug report 2026-11-25-201055: the same loft, hollow 4 mm inward, open is one of the four sides. At the circle the opened side A (distance 0) is tangent to its neighbors B (distance −4). This is the row "tangent, different distances" of the table above: the offsets lie apart in parallel at the circle, and whether they meet further back is decided solely by how B is extended beyond its end.

| | Extension in u | Consequence |
|---|---|---|
| our loft | the map of the parameter is extended, the point runs on along the curve of the section: at the circle on the circle | the offset wall runs concentric to A at the circle (45.6 and 49.6 mm) and never meets A there. The branch A ∩ B' comes down to z = 10.6 mm and rises again; it does not reach the plane of the bottom (z = 4) |
| NURBS with us: C2 transition, then ray | the surface runs straight on | the branch runs down to z = 4 and ends there |

**Principle.** *A loft extends like the surface it is, not like the curves from which it is built: beyond its end in u each section runs straight on, by the same rule as a NURBS (C2 transition, then ray).* In v it already does this. This applies to Loft and Guided Loft.

| Section | today | then |
|---|---|---|
| line | straight on | straight on (the same) |
| circular arc, ellipse | on the circle or the ellipse | transition and ray |
| piece of a spline | on the rest of the spline, behind it its extension | transition and ray |

The rule that the regions of the faces grow until the branch of an edge reaches its vertex was built as an experiment and has been taken out again: without the straight extension the region grew, and the vertex still did not come. Since the bottom-up construction the region follows from the point of the vertex, which is known before the edges.

**Costs:** the evaluation, the enclosures and the bounds of a section beyond [0, 1] (`CurvePiece`, the Guided Loft correspondingly), the ends of the spans there. **Risk:** Extend, Boolean and fillet that use a loft beyond its u end change their shape there.

**Deviation in building.** The risk materialized: a loft that runs straight on everywhere broke Extend, Boolean and fillet (report 214759 is the regression of the first attempt). Extend needs the natural continuation, because its boundary curves follow their curve. Therefore built is: the loft stays as it is; the skin (Offset Surface, Hollow, Thicken) takes for each face the loft that runs straight on beyond the region of the face (`LoftSurface::straight_beyond`, `Surface::straight_beyond`; the section beyond is the ray along the tangent at the end, without the C2 transition), and offsets this one. Within the region of the face both are the same loft. The Guided Loft stays natural, it is not measured.

**Open (2026-12-14): a blend on a loft in the skin.** The deviation leaves two continuations of one loft side by side in a skin: the Face of the loft grows over the straight loft, while the offset of a blend that rolls on that loft (`surface_offset`: a new blend between the offsets of the supports of its definition) rolls on the natural loft. Within the region of the Face both are one surface; where both Faces have to grow beyond the end of the loft in u, they part, and the smooth Edge between them has no common image: the corners at its Vertex end apart, and a closed fan of three Faces splits by no rule (`VertexSplits`). Measured: the hair dryer shells and the housing at Lip 1 (feature 46): the inner wall of the junction (the offset of the round of 8 mm, radius 10 inside) and the offset loft of the handle part by 0.058 mm 1 mm below the parting plane, where the lip makes them grow (the ball of the inner round lies 9.875 from the offset loft at u = −6.8 against 10.000 over its range: its support is the offset of the loft whose arcs continue as circles, the Face that of the loft whose sections run on straight); the widened handle (`shell-lofted-handle-widened-133134`) at Hollow 1 (feature 28): 0.0008 mm at the Vertex where the round of its rim meets the parting plane. Since 2026-12-15 the Lip no longer meets it: its band moves on steps, and the walls beside it stay where they are ([lip.md](lip.md#as-built), 12); the widened handle still does. One rule would close it, either way: the skin runs every loft on straight beyond the region of its Face also as the support of a blend whose offset it builds (the supports of the new blend straight beyond the regions of their Faces, so that a blend and the Faces beside it roll on one surface), or the loft runs straight on everywhere as the principle says, once Extend, Boolean and fillet hold on it, the cause of the deviation. Not decided.

**Measured:** 201055 builds with 11 faces in 113 ms. Volume 153,026.88657 mm³ against 153,026.88670 mm³ from an independent integration (loft minus cavity, per height the cross sections of the exact offsets of the straight surfaces).

## Nested difference

**Principle.** *If the boundaries of two solids meet only along the boundaries of their common faces and the inner lies in the outer, then the boundary of the difference is the outer without the common pieces and the inner reversed.* Nothing is intersected, and every edge stays what it was (`OperationsWorld::subtract_nested`, module `nested` in `pm-operations`).

| Condition | Check | otherwise |
|---|---|---|
| both are solids with exactly one shell | topology | Boolean |
| a common face lies on the same surface with the same side (equal data, also the same parameters) | comparison of the surface | no common face: the faces meet, so Boolean |
| the face of the inner has one loop, and its neighbors are not common; likewise the neighbors of the face of the outer | topology | Boolean (two open faces next to each other, open face with a hole) |
| no other face of the inner meets a face of the outer, except along their edges on common faces | the boxes separate (`EnclosedFace`), otherwise the intersection of the faces | Boolean |
| the common face of the inner lies in the interior of that of the outer | one point per loop | Boolean (the wall leans over the opening) |
| the inner runs from the common faces into the material of the outer | the edges are convex; without a common face a point | Boolean |

The hollow calls it when the offset consists of exactly one solid. The Boolean is the general case and the test against it. None of the conditions relies on the inner being an offset: what the Boolean would have asked is checked here and not presupposed.

**Separated without intersection.** Whether two faces meet is decided in the most frequent case by the tree of boxes that the search for intersections also uses: if the (oriented) boxes of all pairs of nodes separate by more than the tolerance, the faces do not meet. `EnclosedSurface` holds the tree of a surface over all pairs, so that its boxes arise only once. It proves only "separated"; what it does not separate is decided by the intersection.

## Measurement (part 204146)

Regular hexagon (circumradius 4.79 mm), swept with 71° twist along a spline, hollow 1.5 mm inward, both ends open. 2026-11-25, release, native, one thread.

| Status | Hollow |
|---|---|
| fit of the offsets, search per edge, Boolean | 14 to 20 s |
| offset surfaces | 9.4 s |
| edges from their neighborhood | 5.7 s |
| nodes without a patch are split at the line that takes the patch from them; curve against surface takes the same tree as surface against surface | 3.3 s |
| arc length of the spine as a held antiderivative | 2.3 s |
| bounds of the offset surface from lengths instead of intervals per axis | 0.66 s |
| nested difference instead of Boolean | 0.35 s |
| one tree per surface over all pairs | 0.16 s |

## Cases of the library

The parts of the library whose program calls `shell(` (445), by the first reason at which the hollow feature on the status of main failed at the offset (96), and what the rule says for them:

| Case | Parts | R | Computation | Status |
|---|---|---|---|---|
| edges and vertices between faces that stay (two or three opened faces at a corner) | 6 | embedded | the images agree: the edge and the vertex themselves | built |
| edge at which a face did not grow up to its new edge | 5 | embedded | the region of the face follows from the points of the new edge | built |
| further edge of a vertex that runs further than the distance from its old end | 3 | embedded | the point of the vertex is known before the edges | built |
| step (round tangent to the opening) | 8 | embedded | step surface | built |
| hole or boss near the wall, ring thinner than 2t (`LoopsPass` at inner loops) | 16 | penetrated | decomposition at inner loops and shells | built |
| round, arc, sphere or torus corner with r ≤ t, cone beyond its apex (`SurfaceEnds`) | 18 | turned inside out | | open |
| spline, loft or NURBS surface with a radius of curvature < t in the face | 14 | turned inside out in a part of the face | | open |
| narrow face whose edges collapse (`Collapses`), band thinner than 2t | 12 | turned inside out | | open |
| vertex with four faces whose offsets do not meet in one point | 5 | embedded, with one edge more | | open |
| knife edge, offsets without intersection near the edge (`EdgeLost`) | 9 | | | open |

Measured with `library run --out` over the 445 parts, on main with this branch: 237 correct (main 209), no regression. Of the 105 at which the hollow feature fails on main, 28 are correct; 66 still fail at the offset (`SurfaceEnds` 39, `VertexSplits` 11, `Collapses` 11, `LoopsPass` 3, `EdgeLost` 2), one at the Boolean B − O (00474069: the Boolean and the merging alone give a valid body, `LoopNotChained` is reported only by the full check at the end of the feature), the rest at later features or at the comparison (Built 3).

## Open points

1. **Faces turned inside out** (`SurfaceEnds`, `Collapses`, `LoopsPass`): built for faces with one loop and for bands between two rings, whose rings are drawn together where the faces across meet and close on them where they do not, that vanish entirely, see [Faces that vanish](#faces-that-vanish); what remains open is what is listed as open there (a gap that is neither a disc nor such a band, partly turned inside out, free-form round with a small remaining radius). The text below is the status before that. Rounds and arcs with r ≤ t, narrow chamfers, cones whose offset runs beyond the apex. Their piece of R has w = −1 and drops out; the neighbors meet directly. For rounds of a blend this is the offset of B without the round (`unblend` of the module `reblend`, the sharp edge comes back), which gives exactly the same for t ≥ r; `unblend` does not know corner faces yet (sphere corners), and for cylinders from arcs of a sketch the recognition as a round is missing. In general it needs the construction of R with faces turned inside out (the surface beyond the center of curvature, with reversed normal) and its regularization by a self-union, for which the arrangement of the Boolean needs pairs of faces of the same body and a selection by the winding number.
2. **Thin regions without an inner loop** (rib thinner than 2t, band of a chamfer): the decomposition at inner loops does not apply. It needs a cut through B whose faces stay (distance 0) and cancel in R(B₁) + R(B₂), or the self-union. One case of this is the bug report 2026-11-26-230700 (investigated on 2026-11-27): Thicken by 8 of an inner wall that is a cone (half opening angle 0.622, chamfer 76 on a sphere r = 80), whose small boundary circle lies 3 mm before the apex (radius 1.74). Offset inward, the offset goes over the axis, the normals of the boundary circle already meet it after 2.15 mm; `offset_with_room` reports `SurfaceEnds(Pole)`. Valid is only the thick body after the self-union: the side of the boundary circle up to its intersection with the offset of the opposite side, the offset cone from there on.
3. **Thicken at a split corner with curved sides and at faces that vanish** (see [Vertices that split](#vertices-that-split)): which surface the side has beyond the end of its edge; planar sides are built. Rule (b) is decided and built, 213724 and 223028 build. 222920 also builds at the common radius. Continuing past a split Vertex and unifying side and step construction remain open.
4. **Splines with tight arcs**: a part of a face is turned inside out (swallowtail in the face); only the self-union explains it.
5. **Extend across a fold of the loft** (report 213439): the natural continuation of the loft folds about a quarter to half a turn beyond the circular arc (S_u → 0, where circle and line run against each other). Extend finds this correctly (`CrossesItself`), but only after 3.4 s: the geodesics of length 64 approach the fold with tiny steps (du/ds ≈ 1/|S_u|), and the fit of the boundary curve needs about 4000 of them. No geodesic crosses the fold, so a check in the path does not apply; a fold check before the fit does not know the region of the face yet. Clean would be that the domain of a loft ends where its surface folds (S_u × S_v = 0 in the continuation), like `DomainLimit::Folds` for the map of a section. Then the geodesic would end at the fold, and Extend would fail quickly with `SurfaceEnds(face, Folds)` instead of `CrossesItself`. This costs a search for roots of S_u × S_v in `LoftSurface::domain` and hits Extend, Boolean and blend on every loft beyond its sections; to be decided is whether the kind of error may change and what `domain` may cost.
6. **Offset close to a center of curvature** (report 223109: hexagon, swept twisted along an arc 5.7 mm beside the path, hollow outward). We build up to 3.1 mm; 3.2 to 3.4 fail cleanly with `VertexSplits`, from 3.5 with `SurfaceEnds` (the offset is no longer proven over the face itself). In between, the center of curvature lies closer to the new edge than an eighth of the room, the offset keeps no room, and the new edge runs out of its region. A finer search of the room (ten halvings) ends at 3.2 and 3.3 in a kernel bug further back and is not taken over. Clean would be the order vertex, edge, face here too: trace the edge on the offsets along its curve and carry out the proof of the surface only over the region that the new loops bound, instead of over a box that is estimated before the edges.
7. **A plan that fails runs all its rounds first.** A skin plan goes round by round, with each gap it finds made part of the next, and that it fails is seen only in the last of them. Every round intersects the images anew. In `hollow-of-a-box-below-a-disc-that-stands-on-a-rod-through-it` the plan of the solid and that of a piece fail either way and the pieces build the Body; since two Vertices that meet leave a gap they fail three and two rounds later, and the Hollow takes 624 marching steps instead of 192.
8. **Thin walls** (`Boolean.IntersectionFailed.NotConverged`). The same part fails inside at 0.001, 0.01, 0.1 and 0.15 mm and builds from 0.2 mm, outside it fails at 0.001, 0.01 and 0.1 mm and builds from 0.15 mm. An intersection in the Boolean does not converge; which pair of Faces it is, and why, is not known yet.
9. **The size at which a Vertex ends is found by halving.** `MeetingPoint::followed_corner` halves its step until it is a thousandth of the way, so the size in `VertexEnds` is known to that, and every halving is a solve that does not converge (`NotConverged` rises by 160 in `hollow-3-thick-of-a-body-whose-edges-run-on-through-a-lost-vertex`). The size is where the determinant of the three normals is zero. There the point is no function of the distance any more, and the determinant falls like the square root of the way that is left. A direct solve therefore needs the point and the distance as four unknowns of the three distances and the determinant, with the derivatives of the normals, that is the second derivatives of the Surfaces.

## Errors of the feature

| Error | when |
|---|---|
| `Parameter.LengthNotPositive` | thickness not above 0 or not finite |
| `Reference` | a face or a body does not resolve |
| `Parameter.NotSolid` | a body is a sheet |
| `Operation.Offset.*` | the offset fails (table above) |
| `Operation.Offset.UnevenWall` | the skin or the pieces gave an offset that is refuted ([The proof of the walls](#the-proof-of-the-walls)): at the Face or the Edge named the walls would not be as thick as asked for |
| `Operation.Boolean.*` | the Boolean between B and O fails |

## Decisions

- **Direct construction where it is proven, otherwise the difference.** The boundary of an opening is in general the symmetric difference of the opened face and its offset (see the table of boundaries), and exactly that is decided by the Boolean with its rules for faces that lie on each other. The direct construction is its special case for nested solids: one rule with checked conditions, not a table of boundary shapes. It was necessary because the Boolean needed more time for twelve pairs of walls that never meet each other than everything else.
- **The offset is an operation of its own** (`OperationsWorld::offset_solid`), not a helper of the feature: it is the same operation as Offset Surface with one distance per face and is suitable for a later Offset Face and Thicken of a solid. Move Face is that Offset Face ([move-face.md](move-face.md)): the operation with the offset on the chosen Faces and the identity on all others. Draft gives the chosen Faces their drafted Surfaces instead ([draft.md](draft.md)); the rule both share is in [local-face-operations.md](local-face-operations.md).
- **Mitre, no rolling-ball fillet** at edges at which the offsets run apart: CADFS extends and intersects.
- **Name `Hollow`** in the code (the token `Hollow` already existed), because `Shell` is the class name of the topology; in the UI the feature is called "Shell", in German "Wandung".
- **The offset of a Face is proven over what the Face needs, not over its box** (decided on 2026-12-15 on the user's instruction to decide alone, after an outside review of the failures of the old parts). The region of a Face is the box of the Face and each place of a vertex and piece of a sharp edge held beyond it, each on its own, with the room beside each (`Needed` in `skin.rs`, `offset_with_room` over parts). An offset Surface is proven regular part by part; a closed form and a fit stay a Surface over the box of the parts, a fit being one rectangle. The branches of the new edges are still followed in the box, from places that are held. Rejected: exempting places outside the old Face (the new edges may run there and must be proven), and a finer proof or more halvings (the proof was right: the box held places where the offset folds). Measured on the old parts: in the five files of the tube (`thicken-ring-walls-of-a-tube-202400` and its copies) the Face of the band fill reaches 1.95 beyond its rim along u ≈ 208 to 223 and 270 to 276 (of a period of 241.5), and the box over those places held the continuation of the fill beyond its rim at u ≈ 158 to 208, where it curls to a radius below the distance of 2; every one of the 121 parts is proven. The Thicken now gets past the Surfaces and fails at the next contract: the sharp Edge between the fill and the round of the end of the tube (`EdgeLost`), where the fill meets the round at 3·10⁻⁵ to 3.4·10⁻³ rad, nearly tangent, so that the offsets cut at a grazing angle; the knit of the fill records no joined Edge as smooth. In the two files of the mirror seam (`fillet-closed-chain-across-a-mirror-seam-191538`, `GlueGunPart(2)`) the new edge itself runs where the continuation of the Face beyond its rim curls to a radius of 2.9 below the distance of 3 (its larger curvature grows from 0.13 at the rim to 0.35 one unit beyond it, where the cross-boundary derivative of the Surface turns quickly along the rim at a vertex): there the offset folds where it is needed, and the Thicken keeps failing with `SurfaceEnds`.

## History

- 11-22: without the feature 0 of the 317 parts correct. First run with offset and Boolean: 124 correct. With `OFFSET_FACE`/`OFFSET_EDGE` in the translator: 157 correct; the rest fail at the offset (table of open points) or for other reasons. Run over all 10,000 parts: 6400 correct (before 6242), 0 regressions. On the status of main with the queries of the real dependency (TDD) and the transform: 180 of the 317 parts correct; first reasons of the rest: hollow fails at the offset 72 (LoopsPass 16, SurfaceEnds 16, EdgeLost 12, VertexSplits 12, Collapses 9, Steps 7), other features 8, Unsupported 35 (e.g. skText 6), TranslationFailed 12, Built 6, Bug 1 (Boolean, part 00474069), Timeout 1 (loft, part 00955558).
- 11-22 (branch of the regularization): images that agree (distance 0), growth from the own image, the search for further edges of a vertex, decomposition at shells and inner loops, steps: 226 of the 445 parts with `shell(` correct (before 198); on the newer main 237 (main 209).
- Time: for lofts the fits of the offsets of the NURBS surfaces and the Boolean determine the costs (part 00495736: plan 17 s, Boolean 17 s, check for penetration 0.2 s); part 00955558 runs into the time limit.
- 11-26: vertices that split and the straight extension of the loft built for the skin, plus the kinks of the offset surface (see [offset-surface.md](offset-surface.md#kinks)). The reports 181832, 182236, 201055, 201929, 202059, 202134 and 214759 build; 213439 fails cleanly at `CrossesItself` (after 3.4 s, open point 5). Thicken at a split boundary corner is built for planar sides; 213724 fails cleanly at the curved side with `SideFails` (open point 3).
- 11-26 (bottom-up construction): the skin first builds points, then faces, then edges, then vertices (the rules of Vertex, Edge and Face). The estimate of the mitre, the doubling of the regions and the search for the vertices as the meeting of two curves are removed. All part tests build the same shapes.
- 11-26 (faces that vanish): a face without a region on its offset is contracted with its edges to a node, and the rule of vertices closes the gap ([Faces that vanish](#faces-that-vanish)). The reports 213351, 213448 and 221452 build. What must remain of the radius of a surface for its offset to be a surface is now the minimum feature size (10 resolutions) instead of one resolution.
- 11-26 (reports after 221452): the image of a closed edge on the offset closes with the period of the edge (225111, Thicken of a sphere with a hole next to its axis: 3 faces, 34,556.72 mm³). The region of a face holds at most one period of its surface (224421, 224757, 224827: faces over the poles of a sphere and of a spindle torus). A proven or fitted offset gets the part of the room over which it is a surface, instead of none (223109: 14 faces, 10,157.65 mm³, hollow in 0.21 s against 0.22 s; open point 6).
- 12-10 (faces that vanish, one rule): a face whose image keeps no region drops out, and the faces beside it meet where their images cut ([Faces that vanish](#faces-that-vanish)). A face of several loops keeps no region where its loops have passed each other everywhere, and a band between two rings is drawn together to one ring edge between the faces across it. Report 2026-12-09-184437 (Move Face of the top and the chamfer of the bore of a sleeve by 3) builds with 112 faces, volume 11887.147981 against 11887.147973 by Pappus. Every other part test builds the same shapes; the through hole whose wall moves past its axis fails as before with `SurfaceEnds`, sooner.
- 12-10 (rings that close): a ring of a face that vanishes closes on the face across it where that face meets no other across the gap: a face of one ring, two rings with one face across, or two faces whose images have no intersection within the reach of the band. The face across covers the side of its ring where that is a disc of its surface, and drops out in turn where it is not. Where every face drops out, nothing is left of a solid; a shell of the image turned against the shell it comes from is nothing ([local-face-operations.md](local-face-operations.md#rings-that-close)). The through hole whose wall moves onto or past its axis closes.

## A round that folds into a planar opening

When an opening plane contains an entire circular section of a rolling band, that arc remains on the plane as the radius grows. A second intersection can bound the material first. In particular, increasing the radius of a concave Fillet by the wall thickness can place the middle of the original arc inside the volume swept by the ball. A trace starting at that middle then stops at a junction on each side.

Let u be the station of the opening and let h increase along the band into the retained half-space. Orient the plane normal N towards that half-space. For the fitted circular section S, form the wave in v

```
W(h,v) = −N · (S(u ± h,v) − S(u,v)) / h.
```

At h = 0 use the derivative along the band. Subtracting the initial section cancels its fitting error before division. The two zeros of W(0,v) enclose the arc that reverses. Follow the angular roots of W(h,v) to their first coalescence, where the maximum of the wave is zero. This gives a path from one cusp to the other that stays on the exposed boundary. It uses the same visibility criterion as the [ridge inside a closed Fillet](fillet-centres.md#a-ridge-inside-a-closed-band).

| Geometry at the opening | Boundary |
| --- | --- |
| The plane does not hold a complete section, or the arc advances everywhere | Trace the ordinary intersection through the known point. |
| Two interior cusps enclose a reversal and the roots meet inside the band | Keep the two exposed parts of the section and insert the returning path between them. |
| A cusp reaches a contact, the roots stay separate or the fitted boundary fails verification | The construction supplies no Edge. The ordinary intersection and fold checks still apply. |

The Edge follows three parameter intervals. The outer intervals slow cubically towards the cusps. On the middle interval a quintic smoothstep advances through a half sine from zero separation up to the tangency and back. This makes the intended position and its first two derivatives agree at each join. Interpolate the two PCurves together and lift the planar PCurve to obtain the Curve. Check the fitted Curve against the band and the distance to the swept balls, including between stations, and check its direction along the opening.

The extra search considers only an Edge with the plane and the band on opposite sides and a single section parameter at the known stations. It scans at most K fit knots before a bracketed solve. With M intervals in the fit, the sampled visibility check costs O(MK) in the worst case and the Curve and PCurves use O(M) space. The regular section needs no interpolation.

## A joint along a common intersection

Two successive sharp Edges can separate the same pair of Faces. Offsetting the Faces determines the new intersection Curve, but two Faces alone leave its joint free to slide. Both corners at the Vertex need the same transverse plane to pick that Point.

At the original Vertex let a and b be the unit tangents of the arriving and departing Lanes in traversal order. Use the plane through the Vertex normal to a + b. Reversing the traversal gives −b − a and preserves the plane. Normalizing the tangents before adding them removes dependence on the two parameter speeds. At a complete reversal there is no bisector and the section remains unresolved. Across a removed gap the Lanes end at different Vertices, so each section still uses the tangent at its own end.

This costs one extra first derivative per such corner. In a mirrored Loft the two one-sided sections of a 2 mm Shell otherwise disagree by about 0.0094 mm, although both projected Points are on the same intersection.

## A shallow seam between offset walls

An intersection can be regular over the length of an Edge and still be returned in two pieces at the seed, where the normal directions almost agree. The two pieces each contain the seed. Neither one alone determines the new Edge.

| Result of tracing from the middle | Selection |
|---|---|
| A unique branch | Keep the ordinary trace and its checks |
| No unique branch on an open Edge with one set of samples | Consider the interior sample with the largest sine between the normals |
| Tie within angular resolution, repeated seed or no transverse sample | Leave the branch unresolved |
| New trace misses any known Point including an end | Reject the branch |
| New trace covers every known Point | Project the original seed onto it and apply the ordinary direction and extent checks |

The cross product of the normals gives the tangent for the second seed. Its length measures the conditioning of this section without depending on parameter speeds. The ordering uses only interior samples because an end may already lie in a junction. This costs at most one extra trace and one Curve projection per known sample on an unresolved Edge. Rings and merged runs with two sets of samples retain their own selection rules.
