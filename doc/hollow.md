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

**The raw offset, object by object** (module `skin` in `pm-operations`, the same rules as for Offset Surface and Thicken, with one distance per face). It is built in the order of dimension, see the bottom-up construction: first points of the new edges and vertices, each a point at given distances from the surfaces of the old faces, found from a known point; then the offset of each surface over the box of its face and these points; then the edges as branches through their points; finally the vertices on the edges. How far a face is offset beyond its boundary thus follows from the points and is not estimated. The tables of Edges and Vertices of the skin are the case S′ = S of the rule of the local face operations, every Face on its own Surface with the identity map ([local-face-operations.md](local-face-operations.md#edges-from-the-images-of-their-points)).

| Edge of B | in R |
|---|---|
| between two faces whose images of a point agree (\|n_a − n_b\| · d within the resolution): tangent with the same distance, or both with distance 0 | its image, the same on both offsets |
| sharp | intersection of the two offsets: toward the convex side the faces grow up to there, toward the concave side they are trimmed there. The new edge is the branch through the point of both offsets next to the midpoint of the old edge ([Edges from their neighborhood](#edges-from-their-neighborhood)) |
| smooth, faces with different distance (a closed face tangent to an opened one) | two images, one on each offset, and between them the step surface (see Steps) |

| Vertex of B | in R |
|---|---|
| all faces with the same distance and agreeing images (one normal, or distance 0) | its image P + d·n |
| otherwise | the point at which the corners of its faces end, through which each of its new edges runs. Per corner it is a point problem on the old surfaces (image of the vertex, image of an edge against the distance of a face, three distances), see the bottom-up construction |
| the corners end at different points | see [Vertices that split](#vertices-that-split) |
| at a step | see Steps |

**Steps.** At a smooth edge between faces of different distance (a closed round tangent to an opened face) the offsets lie apart in parallel; R connects them with the step surface, the ruled surface C(t) + s·n(t) along the common normal between the two images (the same surface as the side face of Thicken). The edge has two images, one on each offset. For the vertices on it: an edge that ends at a vertex at which one of its faces has a step ends where it meets the image of the step on this face, otherwise where it meets its neighbors. If the two edges of a corner of a face end at different points, the segment between them is an edge of this face and of the step surface; segments with the same ends are one edge. This explains the three cases of the library: the vertex of step, wall and bottom (the bottom face gets the segment), the sphere corner of three rounds at the opening and the mitre of two rounds (both steps share the segment). Read at a vertex of four faces where an edge between two faces has a step at neither of them (the end of the band of a Lip inside its rim, [lip.md](lip.md), the first user): every corner of a face ends at its point; an edge whose two corners end at different points ends at the one it reaches first along its new curve, and the segment to the other is an edge of the face whose corner ends there and of the step face; a corner without a point and without a step leaves its edges to the corners of their other faces (`step_vertex_plan`). Where both corners of every edge end at one point, this is the reading above. The cells of the naming callback carry the IDs besides the names (`SkinCell::Face(FaceId, &Name)`, `SkinCell::Step(EdgeId, Option<&Name>)`), so that a caller that split faces or made edges before the skin tells them apart.

**Computation: the winding number is additive.** R is never built as a self-penetrating surface. Only valid solids are built, and O follows from them with the Boolean:

1. If R keeps the topology of B and does not penetrate itself (checks below), O is the solid that R bounds.
2. If the boundary of B splits into cycles, ∂B = ∂B₀ ∓ ∂M, whose auxiliary faces cancel each other and are moved like the face on whose surface they lie, then R(B) = R(B₀) ∓ R(M) and w = w₀ ∓ w_M. Where R(B₀) and R(M) are embedded, O = O(B₀) ∖ O(M) or O(B₀) ∪ O(M), exactly and without assumption about the position of the two. The decomposition that is built is the features at inner loops.
3. What is neither embedded nor decomposable fails with the object at which R changes topology (validity).

**Features at inner loops.** A loop L of a face F that bounds a disc on the surface of F (every inner loop of a plane, on a periodic surface one that does not wind around it) is the foot of a feature M: the faces beyond L, collected via their edges up to faces they reach only at inner loops (the other end of a through hole). The kind follows from the edges of its feet:

| Edges at the feet of M | M | B | O |
|---|---|---|---|
| all convex (hole, pocket, slot) | depression: the space the faces of M enclose | B₀ − M | O(B₀) ∖ O(M) |
| all concave (boss or rib within the face) | protrusion | B₀ ∪ M | O(B₀) ∪ O(M) |
| mixed or smooth | no feature | – | – |

B₀ is B without the faces of M, each face with a foot closed over it. M is closed by caps: the pieces of the surfaces of the feet within the loops. Each face of M is moved as in B, each cap like the face of its foot, so that the caps cancel in R(B₀) ∓ R(M). It is decomposed when R(B) does not keep the topology at a face with inner loops (`LoopsPass`, `Crosses`): at all inner loops of B that are features. B₀ and each M are offset again by the same rule. If O is empty (a ring or a plate that is not thicker than 2t), the feature fails with `NoRoomForWalls`: nothing is hollowed out (reports 2026-11-26-234046 and -234137, "Shell 9 does nothing. Should error."; until 2026-11-27 the whole body stayed wall and the feature did nothing).

**Names.** The wall of a face is called `Offset(Face)` after the face whose offset it is (token `Offset`); a face of O on an opened face is called `Side(Face)`. The faces of B keep their names, also the pieces of an opened face that remain boundary. The body keeps the name of B. Edges and vertices are named by the namer at the end of the feature. A query of CADFS for `OFFSET_FACE` of a face names the wall `Offset(Face)`, one for `OFFSET_EDGE` of an edge the edge between the walls (or wall and boundary) of the two faces of this edge.

## Validity of the offset

The raw offset is built if it can keep the topology of B. The plan checks this before the World changes, and the offset is checked after building; what does not hold and cannot be decomposed is a clean failure with the object that shows it, never an invalid body for the Boolean:

| Check | Error (`SkinError`) | Example |
|---|---|---|
| the surface has an offset over the face | `SurfaceEnds(Face)` | cone beyond its apex; a round of radius r ≤ t inward vanishes ([Faces that vanish](#faces-that-vanish)) and fails only where its neighbors do not close the gap |
| every edge keeps length and direction | `Collapses(Edge)` | wall between parallel faces that run past each other; a face that keeps no region in the process vanishes |
| the offsets of a sharp edge meet near it | `EdgeLost(Edge)` | knife edge whose offsets run far apart from it |
| the corners of a vertex end in one point through which its edges run | `VertexSplits(Vertex)` | vertex with four faces at which a new edge would have to arise |
| the step surface has an area, and its corners close | `Steps(Edge)` | corner of a face whose edges end at steps of different edges |
| the loops of a face keep their sides | `LoopsPass(Face)` | plate thinner than 2t, hole whose offset grows beyond the outer contour |
| no two faces without a common edge intersect | `Crosses(Face, Face)` | cavity that grows into the wall |

The side of a loop relative to another is read at the nearest point of the other loop: in a lane to its left, at a corner that turns toward the face, to the left of both lanes, at a corner that turns away from it, to the left of one of the two. A lane on whose line through the corner the point lies within the tolerances tells no side there: the point lies on its extension beyond the corner, and the other lane decides; on the lines of both, the point lies on the loop. (A ring with a bar through its wall: the end of the arc where the bar left the outer circle lies on the extension of the edge of the bar inside the hole, whose corner with the inner arc is the place of the inner loop nearest to it.) Checked are start and midpoint of each lane. A loop that crosses another between these points, and a loop the plan does not compare at all (one whose lanes all lay on a face that vanished, rebuilt from the new edges where the faces around that gap meet), are found once the offset is built: the skin of every solid asks every face that changed with the exact test of the full check, which for the offset of a whole solid is every face, before anything takes a point in a face ([local-face-operations.md](local-face-operations.md#the-solid-taken-by-its-features), "A skin holds only where the Loops of each of its Faces bound a region"). The old tutorial part shows why: a block with a boss whose top edges are rounded with 5, a pocket in the boss 10 from its sides, hollowed by 5 inward. The rounds vanish, and the top of the boss meets the offsets of the sides along new edges that lie on the offsets of the walls of the pocket: its two loops lie on each other, and the nested difference raised a bug at a point in that face. Asked, the skin fails with `LoopsPass`, and the offset is taken by its features: the pocket is a depression, taken out of the offset of the block with the boss, of which nothing of the boss is left beside it.

## Edges from their neighborhood

**Principle.** *The raw offset keeps the topology of B. So each of its sharp edges is the continuation of an old one, and a point of it follows from a point of the old edge.* The intersection of two offsets is here not a question "where do these surfaces meet?", but "where has this point moved to?". Only where parts can meet that are not neighbors in B is there a search.

The rule for a sharp edge:

1. **Points.** At five places of the old edge (start, end, three in between) the point at the distances of its two faces in the plane across the edge as a face carries it there ([The plane across an edge that its faces carry](#the-plane-across-an-edge-that-its-faces-carry); for an offset the plane through the place perpendicular to the tangent of the old edge) (`beside`, `MeetingPoint::beside_feet`: three equations in the three coordinates, the Jacobian matrix are the three normals). It is sought beside the images of the place: each image carries the place to a point of its own, around which it is its tangent plane to first order, and Newton starts where the two tangent planes meet in the plane across. The old point is no start: where an image moves the place by more than its radius of curvature, the old point lies nearer to another meeting of the three (the foot of a boss that stands out of a side by a sliver, moved across by more than its radius: the old place lies inside the moved cylinder beyond its axis, nearest to the arc opposite the one sought, and the Edge would be followed from there around the wrong side). Where the two tangent planes do not meet in the plane across within the model space, the place has no point. Where the faces are tangent at a place and have the same distance, the point is the image of the place.
2. **Regions.** Each piece of the old curve of the edge between two places, moved by how far the point at each of its ends lies from it, plus the foot points of the points of the vertices: this determines over which region each surface is offset. Beyond that the surface gets room for tracing as far as its offset has it (`offset_with_room`): all of it; otherwise for a closed form what it has of it (a cone up to the apex), and for a proven or fitted offset the largest share of the room on each side over which it is a surface, searched to an eighth of the room. In a direction in which the region thereby covers a period of the surface (next to a pole a step along the pole has no length), it is exactly one period around the middle of what is held.
3. **Curve.** From the point near the middle the branch is traced to both sides up to the end of the regions, without search, with the proofs every traced intersection curve has (`GeometricAlgorithmsSurface::branch_near`). The new edge runs along the branch in the direction that keeps the side of each of its faces it ran on ([The direction of a new edge](#the-direction-of-a-new-edge)).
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
| sharp, the branch leaves the region between two known points (the edge moves differently in between than at its points) | – | what follows fails at `VertexSplits` or `EdgeLost` |

The search remains the general case against which `branch_near` is tested. Offset Surface and Thicken use the same `skin`.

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

2026-11-25. All three thicknesses are built without errors: 10 faces, each wall an offset surface with four edges, no corner in Q. Compared is one of the four corners in z = 0 with the Newton solution on the exact offsets of the ruled surfaces extended straight beyond z = 0:


The rebuild is that of the whole document (import and shell).

Our status (release, native, one thread): before, `VertexSplits` after about 2.6 s; with the offset surface over the loft instead of the fit the same failure came after 24 ms; with the rule above the hollow builds in 88 ms. Volume 277,945.95136 mm³ against 277,945.95162 mm³ from an independent integration of the cross sections (exact offsets of the ruled surfaces, per height the corners with Newton).

## Vertices that split

Signed off on 2026-11-25, built on 2026-11-26 for Hollow and Offset Surface (module `skin/split` in the kernel).

The occasion are the bug reports 2026-11-25-201929 (Hollow), -202059 and -202134 (Offset Surface) and the 11 parts of the library that fail at `VertexSplits`. It replaces open point 3.

**Principle.** *A corner of a face ends where its two new edges meet on the offset of the face. A vertex becomes as many points as its corners have different ones; the segment between two points belongs exactly to the faces whose corners it separates.* The rule of steps ("if the two edges of a corner end at different points, the segment between them is an edge of this face and of the step surface") is its case with one step.

Whether the faces of the skin go all around the vertex decides to whom the segment belongs:

| Vertex | Corners | in R |
|---|---|---|
| one point for all corners | meet | the vertex, as today |
| at a step | end differently | as today: segment between face and step surface |
| at the boundary of the faces (sheet): the faces run from one boundary edge to the other | the corners of two neighbors f, g end at different points of their common new edge | the edge f–g ends at the first of the two points; from there to the second the face that reaches further continues on the same curve with a free edge |
| all around, four or more faces | end differently | two faces that were not neighbors at the vertex become neighbors: one point per three faces, between two points a new edge that is the intersection of the offsets of the two new neighbors (decomposition of the cycle into triangles, k − 2 points and k − 3 new edges for k faces) |
| all around, three faces | end differently | `VertexSplits` (three faces have one common point, or their intersection curves are not the ones that belong together) |

**The point of three faces.** Where three faces of the cycle follow each other, it is the end of the corner of the middle one. For any other three, and where that corner has no point, it is the point at the three distances found by Newton from the middle of the node: the centroid of the vertices of its gap, the vertex itself where no gap draws it. The first step from there is the common point of the three tangent planes at the feet of the middle, which a vertex of a gap, where the faces beside it touch, does not give (principle 4 of [delete-and-patch.md](delete-and-patch.md)). Where two of the three are neighbors in the cycle, the point lies on the new edge between them. A new edge that is a branch has its parameter there from the foot of the point; an edge that keeps its image (neither of its faces moves, as around every gap of a patch) has it from the corner that found the point, and for a point found at the three distances from its foot on the image (`LiftedCurve::foot_of`, `split::placed_on_images`), where the point lies on it within the tolerance of the vertex (a round whose end ran over a corner of its support: the bottom, the front and the wall of report 2026-12-11-165340 do not follow each other around the round and meet on the edge between the front and the wall, which stays).

**Which decomposition.** For k faces there are several. The one that applies is the one in which no face is turned inside out at the vertex: its corner runs from the arriving edge via the new edges to the leaving one, without folding over. This is the rule of the winding number (w ≥ 1), read at the vertex. If no decomposition or more than one fulfills it (saddle), it is `VertexSplits`. The arriving and the leaving edge count over their whole length, each from the place of its other end (from its middle where it ends at the vertex with both ends), and where both come from one other vertex they follow each other there as they do at the vertex, the corner being the whole loop of a triangle: a decomposition that brings an edge back turned around, between the same two faces but running the other way, folds the corners of those two faces over wherever along the two edges they cross, also far from the vertex (the node of an edge that collapsed between two corners lies a whole edge away from the points of the right decomposition).

| Case | Faces in the cycle | Decomposition |
|---|---|---|
| 201929: fillet that runs out in a tangent end (width 0) | bottom, A, fillet, B | A–B become neighbors: the fillet ends in Q with a tip, from Q to the bottom runs the edge A–B. The other one (fillet to the bottom) intersects the two edges of the fillet before the bottom: folded over |
| vertex with four walls whose offsets do not meet in one point | four | the diagonal whose edge runs the right way round in all four faces |
| 202059, 202134: two faces of a sheet with two boundary edges whose images meet the new edge at different places | A, B, boundary | free edge of the face that reaches further |


**Built:** the plan of a vertex with several points for the two new rows, the new edge as the intersection of two offsets with a known start point, the names of the new edges and vertices.

**A vertex of two tangent pairs on a sharp edge (the crease of the SubD pebble, measured 2026-12-07; built: the extension of the Surfaces of the cells reaches the feet, see [nurbs-extension.md](nurbs-extension.md)).** Four faces meet at the vertex in two pairs, each pair tangent across a smooth edge that ends on the crease, the crease running on between the pairs: the faces A, B (tangent) and C, D (tangent), the crease edges A|D and B|C. Their offsets by one distance are two smooth surfaces that meet in one curve, the new crease; the image of the smooth edge of A and B ends on it in the point P_a, that of C and D in P_b. The corners of A and B end in P_a, those of C and D in P_b; where P_a and P_b coincide within the tolerance of the vertex the vertex is one point, as before. Otherwise the rule of the closed fan holds without a new case: four faces, two points, one new edge between them, the intersection of the offsets of the two faces that become neighbours; it is above the minimum size where the points are 1.5·10⁻³ mm apart, as at the pebble (Vertex 123: P_a = (−4.45612, 4.39508, −1.16518), P_b = (−4.45763, 4.39492, −1.16518), the cut pebble hollowed by 0.8 mm). The code builds this at seven of the eight Vertices of the pebble whose fan it splits. At the eighth the corners of two of the four faces (one of each pair, adjacent in the fan) have no point, because the first point of the image of the smooth edge has no foot on the face beyond the crease (`LiftedCurve::reaching`, `SolveError::Unheld`): the Surface of that face has no extension beside its box ([nurbs-extension.md](nurbs-extension.md)). The two triples of faces that contain a pair of tangent faces and whose corner is missing then get their point from the three distances, which is ambiguous within the zone of the touch of the pair (1.5·10⁻³ mm is within it): one of them found P_a for the triple whose point is P_b, and neither of the two triangulations of the fan passes the test of its points on the sides. So the vertex is not mis-classified and no rule is missing from this document; what is missing is the foot of a point beside a face whose Surface does not reach. With the extension of every NURBS side limited to one width of its direction (a prototype), and now with the reach of rule B of [nurbs-extension.md](nurbs-extension.md), the hollow builds: 217 Faces, 217.45 mm³; the mesh of its Faces encloses 217.30 mm³ by a column integration, and every point of its Faces lies on the pebble or 0.8 mm inside it, within 0.01 mm. A triple that contains a pair of tangent faces has its point where the image of their smooth edge reaches the offset of the third face (the row "a smooth edge between them" of the table "The vertex at a tangent end"); `triples` asks the three distances for it where the corner has no point, but the image reaching the third face needs the same foot, so asking for it would not help without the extension.

**Thicken at a split corner** (bug report 2026-11-25-213724, built on 11-26 for planar sides). At a boundary corner at which two faces meet at an angle, the vertex V becomes in the skin two points P1 and P2 with the free edge P1–P2 between them (the boundary of the face that reaches further); in the other position it stays one.

**Curved sides at a split corner: rule (b), decided on 2026-11-27** (reports 2026-11-25-213724, 2026-11-26-223028 and -222920; measured on 2026-11-27). In report 213724 the boundary edge is a straight line on the curved side of the loft; its normal turns along the edge, the side face C(t) + s·n(t) is not a plane, and the image of the edge reaches beyond its end (up to P1). The ruled surface over the region of the edge does not carry this extension, and the line V–P1 does not lie on it: Thicken fails cleanly with `SideFails` or `SidesDoNotClose`. Two rules come into question: (a) the ruled surface extended along the normal beyond the end of the edge, on which the line V–P1 in general does not lie (the side face needs a curved edge from V to P1), or (b) the surface of the lines between edge and image by equal fraction of their regions, which ends with the line V–P1 and is the same plane in the planar case.


At the corner V = (−27.472432, −1.685045, −4.150346) of 223028 lie P1 = (−26.973413, −1.972501, −5.153587) and P2 = (−27.017298, −2.050031, −5.149033), the free edge between them is 0.0892 mm long and straight. The side face of a boundary edge is the ruled surface along the normal, extended beyond both ends of the edge (control net 3 × 16, across from −0.01 to 1, lengthwise 0.64 mm beyond V). The edges V–P1 and V–P2 are curves on it, 2.06·10⁻³ mm beside their chord. The corner face is the plane through V, P1 and P2; V–P1 lies up to 1.5·10⁻⁴ mm beside this plane.

**Decision.** Rule (b), as the one rule of all sides (the user approved the decision on 2026-11-27; chosen because it is exact, gets by without intersecting two side faces and without tolerance, and in the ordinary case stays the ruled surface along the normal): *the side of a boundary edge is the ruled surface between what the edge is in the two positions; points of equal fraction of their regions are connected by a line.*

| In one position | in the other position | Side |
|---|---|---|
| edge | its image over the same region | the ruled surface along the normal as today, with its special cases (plane, cylinder, cone, extrusion) |
| edge | its image, which reaches beyond an end or ends before it (a sharp edge of the sheet ends at the boundary vertex) | the ruled surface between both; it ends with the line V–P. Where everything lies in one plane, the plane |
| vertex | free edge P1–P2 (split corner) | the cone from V over the edge (built) |
| edge of a face that vanishes | point of the node | the cone from the point over the edge |
| edge of a face that vanishes | free edge of the node | the ruled surface between edge and free edge |

Every edge between the positions is then a straight line that both surfaces next to it contain as a generator: exact, without intersecting two side faces and without tolerance. The price: at a boundary vertex at which a sharp edge ends, the side no longer stands exactly along the normal, and a side that would be a cylinder or cone there (circular arc as boundary edge) becomes a ruled surface as NURBS. Rule (a) would keep these sides analytic, but needs for every edge between the positions the intersection of two surfaces, for the corner face a tolerance or planar intersections, and for the edge of a vanished face a second rule.

**Built on 2026-11-27** in `ruled_side` (`crate::ruled`), for Thicken and the steps of the skin: the reference surface against which each candidate is measured, and the fit, are the surface of the lines between the two images by equal fraction of their regions, counted in the direction of the edge (`SideImage`). The unit test that expected `SidesDoNotClose` at the arcs of two folded faces now builds a valid solid (`sides_whose_images_end_off_the_normal_lean_and_close_with_the_straight_edge`). Still open is 222920 (`SurfaceEnds` at r = t): the rebuild below.

Part of this is the rebuild that report 222920 demands ("should use the same algo altogether"): a boundary edge is a step between the two positions of the same face (tangent, different distances). `side_plan` and `cone_plans` in `thicken` and `step_plan` and `step_vertex_plan` in the skin solve the same task over the same `ruled_side`; as one implementation, the rule of vertices and that of gaps also apply in Thicken, and the row "gap at the boundary of a sheet, or at a step" of the table of gaps follows from it.

## Faces that vanish

Signed off and built on 2026-11-26 (module `skin/gap` in the kernel). The occasion are the bug reports 2026-11-26-213351 (hollow 12 mm, `Collapses`), -213448 (hollow 4 mm, `SurfaceEnds`) and -221452 (hollow 2.1 mm on a twisted sweep, `SurfaceEnds`): all three hollows should build, and in all of them a face has no room inside. For faces with one loop the section replaces open point 1. The band between two rings was added on 2026-12-10 for Move Face (report 2026-12-09-184437), with the one rule that the principle below states for every gap.

In the plane, a piece of a contour whose offset keeps no length fails the wall of a thin feature (`WallTooThick`) instead of vanishing; this rule, built once in the offset of a chain of curves, would replace that failure there ([thin-features.md](thin-features.md), "Open points").

**Principle.** *A Face whose image keeps no region drops out, and the Faces beside it meet where their images cut: each grows over the gap on its image until it meets the others. The gap is drawn together to where they meet, and what they meet in is found as for any sharp Edge and any Vertex: two Faces are neighbours along the branch of the intersection of their images there, sought beside the places where they met the Face before; three meet in a point; where more meet, the rule of [Vertices that split](#vertices-that-split) decides (no Face turned inside out). A Face that meets only itself across the gap covers it on its image, and its Loop there drops out. Where the Faces beside do not meet, the gap is not closed, and the operation fails with what showed it.* This is the row "turned inside out" of the winding number (w ≤ 0 drops out, the neighbors meet directly), as a computation. What the gap is drawn together to follows from its shape; every row is the same rule:

| The gap | Faces beside | Drawn together to | Built |
|---|---|---|---|
| a disc: a Face of one Loop, or Faces that are a disc together, with k ≥ 3 Faces in the cycle around it | k | a **node**: the point the k Faces meet in, or the points of a decomposition of the cycle into triangles, k − 2 points and k − 3 new Edges, the tree of new Edges dual to the decomposition | yes (table below) |
| a band between two rings: a Face of two Loops, each one ring Edge (an Edge without Vertices), with a Face A across the one and a Face B ≠ A across the other, whose images cut where the band was | 2 | a **ring**: A and B become neighbours along one ring Edge, the branch of the intersection of their images. It is sought beside the places of each ring of the band, in the plane across the ring there, as the points of a sharp Edge are ([Edges from their neighborhood](#edges-from-their-neighborhood)), and followed once around from the place nearest the middle of the ring of the lower ID, whose ID it keeps | yes: report 2026-12-09-184437, the chamfer of a bore when the top moves up past it |
| a lens: a Face of one Loop of two sides between the same two corners, with a Face A across the one and a Face B ≠ A across the other (the cap of a column where a ball cut it beside its start). A corner is a Vertex that carries shape; a side is the run of Edges between two corners, joined at Vertices that carry no shape (below) | 2 | the band between two rings with Vertices on it: A and B become neighbours along one Edge between the two corners, which stay, found as for the band beside the places of the Edge of the lowest ID of each side; every other Edge of a side is drawn to a point; a Vertex that then carries no shape goes, its two Edges merged into one (`merge_edges_at`) | yes: Delete and Patch of that cap, 2026-12-10 (the plan of the Move Face reports). In an offset a lens is a gap only where its Surface is turned inside out everywhere; where a Vertex of it is then left between A and B alone, its point is not decided by its corners and the plan fails with `VertexSplits` (not run) |
| the same band, where the images of A and B do not meet where it was (no intersection within the reach of the gap that lies beyond both rings, on the side of each away from its Face), or A = B; a Face of one ring (the wall of a through hole moved towards its axis by its radius or more: the top and the bottom are parallel; a peg thinner than 2t; a ball on the side of a column) | 1 per ring | nothing: each ring closes on the Face across it, whose Loop there drops out. That Face covers the side of the ring away from it where that side is a disc of its Surface (`disc_loops`), and the hole closes; where it is none and the Face has no Loop left (a plane inside its ring), it keeps no region and drops out in turn; where it is none and the Face keeps a Loop, the gap is not closed and the operation fails with what showed it. Where every Face drops out nothing is left of a solid; a shell of the image turned against the shell it comes from is nothing ([local-face-operations.md](local-face-operations.md#rings-that-close)) | yes, 2026-12-10, with the decision as an intersection of the two images over their reaches |
| the same band, where the images of A and B lie on each other where it was: its two rings have come to lie on each other (the top of a column moved down onto its bottom; the underside of a flange moved down onto the flange below the neck; the top of a boss moved down into the top of the plate) | 1 per ring, or 2 | by the sides A and B face there. **Opposite sides:** the two enclose nothing between them, a solid thinner than the resolution, which has no interior: as where they have passed each other, each ring closes on the Face across it (the row above), and what follows from that follows here (a column is gone; two flanges are two shells lying on each other, which the Boolean combines, see [the shells of the image](local-face-operations.md#the-shells-of-the-image-are-combined-by-the-boolean)). **The same side:** A and B go on as one Face across the ring; the ring Edge between them is no branch of an intersection, the plan fails with the error that showed the band, and the solid is taken by its features, where the Boolean merges the two | opposite sides: yes, 2026-12-11 (report 2026-12-11-123747, the end of a column standing in a ball moved in by exactly its length); the same side: by features |
| a band whose Loops have several Edges, or several Faces across a Loop | p + q | a ring of new Edges between the p Faces across the one Loop and the q across the other, with the points where three images meet along it | no: it needs those points in their order along the ring, the rule of Vertices for a ring. It fails with the error that showed the gap |

**The Edge drawn over a lens or a band runs between its corners wherever its branch goes.** The places beside the two sides of a lens (or the two rings of a band) only find where the branch of A and B is followed from; between the two corners the branch may run far beyond the boxes of the Faces as they are: the hidden arc of the rim of a column whose end a ball covers runs 200° around the end, while the lens of the ball is a small cap (fuzz layout 1/16, 1/13). Where both images are analytic, so that each is its Surface wherever that has points, the branch is followed over their whole Surfaces within the model space (`drawn_region`); otherwise within their regions as for any Edge. Where every Face at a Vertex has the same image (distance 0, the patch inside a decomposition), each new Edge runs through the image of the Vertex: an image Edge at the parameter of its old end, a branch at the foot of the image, within the tolerances, or the plan fails with `EdgeLost` (it never holds a Vertex whose Edges end elsewhere).

**A Face of the image bounds its region as before.** The plan sees the Loops of a Face that keep their Lanes; where Edges of a gap are drawn together, the Loops are seen as they are built (`unwound`, after the skin and after a patch is built): the windings of the Loops of a Face around its Surface, in sum, along a direction no pole closes, are those of the Face before (a closed curve keeps its turns while it moves on the Surface), and on a Surface without a pole it has no more outer Loops, no more holes and no more Loops that enclose nothing than before (a Loop keeps the Face on its left; one may close and vanish, none turns into the other kind). Where an image does not, the skin or the patch fails with `LoopsPass`: the side of a column that starts in a ball, left open below where the ball is taken away, would wind around its cylinder (2/182); the end of a column whose side moves in past its axis would bound the disc inside the ball from the other side, or along one arc twice (1/98).

**Vertices that carry no shape.** A Vertex at which exactly two Edges meet, both between the same two Faces, is no corner of either Face (`VertexRef::carries_no_shape`): only those two Faces meet there, and the Vertex splits the run of Edges along which they meet, e.g. where the circle in which a plane cuts a sphere runs through a pole of the sphere, which no curve in the parameter plane of the sphere passes (the Boolean splits the circle there). Such a Vertex is no topology the skin has to keep, so it changes no decision of the gaps: a side of a lens runs through it (row above), and an Edge that collapses at it, because a Vertex of the Faces has moved along the run past it, is **drawn to a point** with it (`Gaps::with_drawn`): the Edge goes, its two Vertices are one node, and the Edge beyond runs on from the Vertex that moved. No Face vanishes for it; before this rule the skin took such a collapse for Faces that keep no region and drew both Faces of the run into a gap, which left a Loop of the Face beside without an Edge. The skin adds no such Vertex where a run comes to pass a pole: a curve in the parameter plane that would run on past a pole leaves the domain of its Surface, and the plan fails with `EdgeLost` (`Surface::holds_pcurve`), so that the offset of the solid takes it by its pieces.

When a face keeps no region:

| The face | how recognized | Example |
|---|---|---|
| its surface is turned inside out everywhere by its distance, or what remains of the radius is no longer a surface at the linear resolution (below the minimum feature size, 10 resolutions = 10⁻⁴ mm, `Principal::radius_clears`) | on the surface alone, before all points (`inverted_by`): cylinder, sphere, tube of a torus and round, offset toward the axis | round r = 3 at wall 4 (213448), rounds r = 2 at wall 2.1, 2 and 1.9999 (221452) |
| each of its edges has run past the corner opposite: no corner of its new loop lies on its side of all other edges (`keeps_no_region`) | when one of its edges collapses, for faces with three to five edges: a region without an old corner would need three edges of which no two were neighbors | corner piece of a top face next to a foot round (213351), band of a chamfer that is narrower than its neighbors grow |
| its Loops have passed each other everywhere: no point of a Loop lies on the side of another Loop it lay on before (`loop_sides`) | for every Face of several Loops once its plan is made: the start and the middle of every Lane of a Loop against every other Loop on the image, by its side seen from the nearest point of that Loop, against the sum of the tolerances of the two Edges (table below) | the band of a chamfer of a bore whose top moves up past it (184437), the wall of a short cylinder whose two circles move past each other |

| The points of the Loops on the image | The Face |
|---|---|
| each on the side of every other Loop it lay on before | keeps its region |
| none on that side: each on the other side, or on the other Loop within the tolerances (`Within`: a band of no width is no region), and the Loops do not cross between the points | keeps no region: it drops out |
| some on that side and some not; or none on that side while the Loops cross between the points | its Loops cross: it keeps a region they do not bound. `LoopsPass` with the Face, as before |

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
| gap at the boundary of a sheet, or at a step | open | the error, as before |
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


213448: 23 faces, 55 edges, 186,124.83 mm³, 7 ms. 221452: 21 faces, 3,817.35 mm³, 203 ms; by hand the cavity is the sharp hexagon with incircle 2.05 over 84.4 mm, 1,229 mm³. All three are part tests with a time budget. All 674 part tests before build the same shapes; `offset/a-block-offset-into-itself-by-more-than-half-its-height` still fails with `Collapses` (parallel neighbors), but needs one round more for it.

**Open: free-form round with a small remaining radius** (221452 at 1.99 and 1.999: `EdgeLost`). Between the thickness at which the inner round still builds well (1.9: r = 0.1) and the one from which it vanishes (1.9999: r = 10⁻⁴), the round would have to be built with r = 0.01 or 0.001. This fails at the points of its sharp edges at the ends: they are searched in the planes across the old edge ([Edges from their neighborhood](#edges-from-their-neighborhood)), and the new edge is an arc of radius 0.01 around the center curve, which these planes no longer hit on a curved and twisted sweep after 1.99 mm of travel (the center curve deviates further there than the arc is large). A continuation in the distance at the point problem does not help, because there is no solution in these planes. It needs the sharp edge from vertex to vertex: its ends are points of three faces that exist, and the edge is the branch between them (open point 4 in the bottom-up construction).

## Extension of the loft

Signed off on 2026-11-25, built on 2026-11-26 with the deviation below.

The occasion is the bug report 2026-11-25-201055: the same loft, hollow 4 mm inward, open is one of the four sides. At the circle the opened side A (distance 0) is tangent to its neighbors B (distance −4). This is the row "tangent, different distances" of the table above: the offsets lie apart in parallel at the circle, and whether they meet further back is decided solely by how B is extended beyond its end.

| | Extension in u | Consequence |
|---|---|---|
| our loft | the map of the parameter is extended, the point runs on along the curve of the section: at the circle on the circle | the offset wall runs concentric to A at the circle (45.6 and 49.6 mm) and never meets A there. The branch A ∩ B' comes down to z = 10.6 mm and rises again; it does not reach the plane of the bottom (z = 4) |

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
3. **Thicken at a split corner with curved sides and at faces that vanish** (see [Vertices that split](#vertices-that-split)): which surface the side has beyond the end of its edge; planar sides are built. Open is 222920 (`SurfaceEnds`): faces that vanish in Thicken, and one implementation for sides and steps.
4. **Splines with tight arcs**: a part of a face is turned inside out (swallowtail in the face); only the self-union explains it.
5. **Extend across a fold of the loft** (report 213439): the natural continuation of the loft folds about a quarter to half a turn beyond the circular arc (S_u → 0, where circle and line run against each other). Extend finds this correctly (`CrossesItself`), but only after 3.4 s: the geodesics of length 64 approach the fold with tiny steps (du/ds ≈ 1/|S_u|), and the fit of the boundary curve needs about 4000 of them. No geodesic crosses the fold, so a check in the path does not apply; a fold check before the fit does not know the region of the face yet. Clean would be that the domain of a loft ends where its surface folds (S_u × S_v = 0 in the continuation), like `DomainLimit::Folds` for the map of a section. Then the geodesic would end at the fold, and Extend would fail quickly with `SurfaceEnds(face, Folds)` instead of `CrossesItself`. This costs a search for roots of S_u × S_v in `LoftSurface::domain` and hits Extend, Boolean and blend on every loft beyond its sections; to be decided is whether the kind of error may change and what `domain` may cost.
6. **Offset close to a center of curvature** (report 223109: hexagon, swept twisted along an arc 5.7 mm beside the path, hollow outward). We build up to 3.1 mm; 3.2 to 3.4 fail cleanly with `VertexSplits`, from 3.5 with `SurfaceEnds` (the offset is no longer proven over the face itself). In between, the center of curvature lies closer to the new edge than an eighth of the room, the offset keeps no room, and the new edge runs out of its region. A finer search of the room (ten halvings) ends at 3.2 and 3.3 in a kernel bug further back and is not taken over. Clean would be the order vertex, edge, face here too: trace the edge on the offsets along its curve and carry out the proof of the surface only over the region that the new loops bound, instead of over a box that is estimated before the edges.

## Errors of the feature

| Error | when |
|---|---|
| `Parameter.LengthNotPositive` | thickness not above 0 or not finite |
| `Reference` | a face or a body does not resolve |
| `Parameter.NotSolid` | a body is a sheet |
| `Operation.Offset.*` | the offset fails (table above) |
| `Operation.Boolean.*` | the Boolean between B and O fails |

## Decisions

- **Direct construction where it is proven, otherwise the difference.** The boundary of an opening is in general the symmetric difference of the opened face and its offset (see the table of boundaries), and exactly that is decided by the Boolean with its rules for faces that lie on each other. The direct construction is its special case for nested solids: one rule with checked conditions, not a table of boundary shapes. It was necessary because the Boolean needed more time for twelve pairs of walls that never meet each other than everything else.
- **The offset is an operation of its own** (`OperationsWorld::offset_solid`), not a helper of the feature: it is the same operation as Offset Surface with one distance per face and is suitable for a later Offset Face and Thicken of a solid. Move Face is that Offset Face ([move-face.md](move-face.md)): the operation with the offset on the chosen Faces and the identity on all others. Draft gives the chosen Faces their drafted Surfaces instead ([draft.md](draft.md)); the rule both share is in [local-face-operations.md](local-face-operations.md).
- **Mitre, no rolling-ball fillet** at edges at which the offsets run apart: CADFS extends and intersects.
- **Name `Hollow`** in the code (the token `Hollow` already existed), because `Shell` is the class name of the topology; in the UI the feature is called "Shell", in German "Wandung".

## History

- 11-22: without the feature 0 of the 317 parts correct. First run with offset and Boolean: 124 correct. With `OFFSET_FACE`/`OFFSET_EDGE` in the translator: 157 correct; the rest fail at the offset (table of open points) or for other reasons. Run over all 10,000 parts: 6400 correct (before 6242), 0 regressions. On the status of main with the queries of the real dependency (TDD) and the transform: 180 of the 317 parts correct; first reasons of the rest: hollow fails at the offset 72 (LoopsPass 16, SurfaceEnds 16, EdgeLost 12, VertexSplits 12, Collapses 9, Steps 7), other features 8, Unsupported 35 (e.g. skText 6), TranslationFailed 12, Built 6, Bug 1 (Boolean, part 00474069), Timeout 1 (loft, part 00955558).
- 11-22 (branch of the regularization): images that agree (distance 0), growth from the own image, the search for further edges of a vertex, decomposition at shells and inner loops, steps: 226 of the 445 parts with `shell(` correct (before 198); on the newer main 237 (main 209).
- Time: for lofts the fits of the offsets of the NURBS surfaces and the Boolean determine the costs (part 00495736: plan 17 s, Boolean 17 s, check for penetration 0.2 s); part 00955558 runs into the time limit.
- 11-26: vertices that split and the straight extension of the loft built for the skin, plus the kinks of the offset surface (see [offset-surface.md](offset-surface.md#kinks)). The reports 181832, 182236, 201055, 201929, 202059, 202134 and 214759 build; 213439 fails cleanly at `CrossesItself` (after 3.4 s, open point 5).
- 11-26 (bottom-up construction): the skin first builds points, then faces, then edges, then vertices (the bottom-up construction). The estimate of the mitre, the doubling of the regions and the search for the vertices as the meeting of two curves are removed. All part tests build the same shapes.
- 11-26 (faces that vanish): a face without a region on its offset is contracted with its edges to a node, and the rule of vertices closes the gap ([Faces that vanish](#faces-that-vanish)). What must remain of the radius of a surface for its offset to be a surface is now the minimum feature size (10 resolutions) instead of one resolution.
- 11-26 (reports after 221452): the image of a closed edge on the offset closes with the period of the edge (225111, Thicken of a sphere with a hole next to its axis: 3 faces, 34,556.72 mm³).
- 12-10 (faces that vanish, one rule): a face whose image keeps no region drops out, and the faces beside it meet where their images cut ([Faces that vanish](#faces-that-vanish)). A face of several loops keeps no region where its loops have passed each other everywhere, and a band between two rings is drawn together to one ring edge between the faces across it. Report 2026-12-09-184437 (Move Face of the top and the chamfer of the bore of a sleeve by 3) builds with 112 faces, volume 11887.147981 against 11887.147973 by Pappus. Every other part test builds the same shapes; the through hole whose wall moves past its axis fails as before with `SurfaceEnds`, sooner.
- 12-10 (rings that close): a ring of a face that vanishes closes on the face across it where that face meets no other across the gap: a face of one ring, two rings with one face across, or two faces whose images have no intersection within the reach of the band. The face across covers the side of its ring where that is a disc of its surface, and drops out in turn where it is not. Where every face drops out, nothing is left of a solid; a shell of the image turned against the shell it comes from is nothing ([local-face-operations.md](local-face-operations.md#rings-that-close)). The through hole whose wall moves onto or past its axis closes.
