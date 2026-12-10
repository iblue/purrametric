# Local face operations

Status: signed off, built: changes 1 to 6 and 8 of the section "New or changed" with Move Face, change 7 (the smooth closure in `pm-oriented-geometry`) with Draft, its first caller. Rounds and chamfers: the rule is built in `OperationsWorld::local_operation` (change 9), which Move Face and Draft call, up to step 3 of its stages, with what the Body records of a blend (`BlendSide` on the Lanes of its contact curves, the course of its run); step 4 is not built. Not built either: the cut-back of a neighbour tangent to a drafted Face where their images cross beside the Edge (the row of the table of Edges for it says why and what would build it).

This document specifies the principle that the features Draft ([draft.md](draft.md)), Move Face ([move-face.md](move-face.md)) and Dome ([dome.md](dome.md)) share with the second step of Lip/Groove ([lip.md](lip.md)), and what it changes in the skin of `pm-operations`, which Hollow, Offset Surface, Thicken and Delete and Patch already build on ([hollow.md](hollow.md), [delete-and-patch.md](delete-and-patch.md), the bottom-up construction). How the code is documented is in [writing-docs.md](writing-docs.md).

## Goal

The earlier application has three features that change some Faces of a solid and leave the rest: `draft`, `moveFace` and `dome`. None of the three gets a principle of its own: each gives some Faces of a solid a new Surface, and the result is the regularized image of the boundary, the rule of the offset of a solid ([hollow.md](hollow.md), Principle). This document states that rule once; the feature documents state only their map, their parameters and their cases.

## Principle

**Rule: a local operation gives every Face of a solid an image. The raw image R of the boundary is every Face on its image Surface, every Edge where the images of its Faces meet, every Vertex where its Edges meet. The result is the set of points that R winds around at least once (winding number w ≥ 1).**

This is the rule of the offset of a solid with an image per Face instead of a distance per Face. The changes of topology (an Edge that becomes a step, a Vertex that splits, a Face that vanishes, a wall that runs into a boss) follow from it as in [hollow.md](hollow.md), without a rule of their own. The maps of the features, and for comparison those of the operations that already build on the rule:

| Operation | Image of a chosen Face | Image of every other Face |
|---|---|---|
| Move Face (Offset) | its offset by the distance d along its normal | the identity |
| Draft | every ruling through the neutral curve turned about its foot to the draft angle against the pull ([draft.md](draft.md)) | the identity |
| Lip/Groove | a Face of the band: its offset by ±h ([lip.md](lip.md)) | the identity |
| Dome | onto the dome Surface, the identity on the boundary of the Face ([dome.md](dome.md)) | the identity |
| Hollow | an opened Face: the identity | the offset by ∓t |
| Delete and Patch | a deleted Face: none, it is a gap | the identity |

### The image of a Face

**Rule: the image of a Face on the Surface S is given by a base Surface S′, a map μ of the parameter plane and a distance d: the image of the point S(u, v) is S′(μ(u, v)) + d · n′(μ(u, v)), with n′ the normal of S′ on the side the Face faces. μ keeps the axes or exchanges them, gives each a sense and adds a shift; it is an isometry of the parameter plane that maps lines along an axis onto lines along an axis.**

The image is a map of the points of the Face, not only a new Surface, because the rule for Edges compares where the two Faces of an Edge take a point of it. The map of the parameters makes it exact and cheap: the image of an Edge that stays an image is its old PCurve under μ (`PCurve::affine_image`, which keeps the parameter of the curve under such a map), and the start values of every search are the old parameters under μ.

| Image | Base Surface S′ | μ | d |
|---|---|---|---|
| the identity | S | the identity | 0 |
| offset (Move Face, Lip, Hollow, Offset Surface, Thicken) | S | the identity | d |
| draft | the drafted Surface of the Face ([draft.md](draft.md)) | by the kind of S, see below | 0 |
| rigid motion M (Move Face Translate and Rotate, not built) | S moved by M | the identity | 0 |

A shift alone is not enough for μ, for two reasons the geometry gives. A Cylinder drafted becomes a Cone, and the `Cone` of the kernel widens along its parameter v by its invariant (half opening angle in (0, π/2)): a drafted boss whose Cylinder runs along the pull has its Cone running against it, so v changes its sense. And the drafted Surface over any other curve is the sweep of a ruling along that curve (`SweepSurface`: u along the profile, v along the spine), while the `ExtrusionSurface` it replaces has u along its profile curve and v along its rulings: the axes are exchanged.

With this the skin needs nothing new to find its points: every point it searches is a point at given distances from given Surfaces (`AtDistance`, `MeetingPoint::at_distances` in `pm-geometric-algorithms`), and for a drafted Face the distance from the drafted Surface is 0.

The Dome is not in this table: its map is the identity on the boundary of the Face, but in the interior it is no map of the parameter plane. It needs none, because the Dome changes no Edge and no Vertex (see Regularization).

### Edges from the images of their points

**Rule: an Edge between two Faces is decided at `EDGE_PLACES` + 1 places along it, ends included, by the images of each place under the maps of its two Faces and by the normals of the two image Surfaces at those images.**

| Images of the places | Normals of the image Surfaces at the images | Edge in R |
|---|---|---|
| agree at every place | – | its image, the same curve on both image Surfaces |
| differ at a place | agree at every place, same direction | a step: an image on each image Surface and the step Face between them on the ruled Surface that joins the points of the two images at equal parameter (`ruled_side`, rule (b) of [hollow.md](hollow.md#vertices-that-split)) |
| differ at a place | differ at a place | sharp: the branch of the intersection of the two image Surfaces through the points beside the old Edge ([hollow.md](hollow.md#edges-from-their-neighborhood)) |

An Edge of a sheet with one Face is its image (sheets are a stage not built, see the open points).

For a sharp Edge the points beside its places are found as today, with one reading made general: **at a place whose images agree, the point of the new Edge is that image, and nothing is searched there.** What the new Edge does at such a place follows from the normals of the two image Surfaces there:

| At a place of a sharp Edge whose images agree | The new Edge there |
|---|---|
| the image Surfaces are tangent (an offset of two Faces tangent at an end of the Edge by one distance) | two branches cross in the image; the new Edge runs straight on through it ([hollow.md](hollow.md#edges-with-a-tangent-end)) |
| the image Surfaces cross (a drafted Face and an undrafted Face tangent to it, at the neutral plane) | an ordinary point of the branch, which is traced to it from a place beside it; the plane across the old Edge is no third condition there, because the new Edge may leave the image across the old one |

The rule replaces the one the skin decides by today (the Faces meet smoothly, `OrientedLaneRef::meets_smoothly`, and they move by the same number, `same_distance`), and it gives the same for every offset, because for S′ = S and μ the identity the images of a point P are P + d_a · n_a and P + d_b · n_b, and an offset keeps the normals:

| Edge in an offset | Images | Normals | Today | The rule |
|---|---|---|---|---|
| tangent, the same distance | agree: \|n_a − n_b\| · d within the resolution | – | image | image |
| both Faces at distance 0 | agree: both are P | – | image | image |
| tangent, different distances | differ by \|d_a − d_b\| | agree | step | step |
| sharp, not both at distance 0 | differ | differ | sharp | sharp |
| tangent, distances that differ by no more than the linear resolution | agree | – | step (the numbers differ) | image: a step lower than the resolution is no Face |

The last row is the only difference, and there the rule is right. An Edge stored as smooth between two Faces whose base is their own Surface needs no evaluation of normals, as today.

The rows a draft and a move produce, by the same rule:

| Edge | Images | Normals | Result |
|---|---|---|---|
| between a drafted Face and an undrafted one, in the neutral plane (the parting Edge) | agree: the foot of a ruling stays | – | image: the Edge stays |
| between a drafted Face and an undrafted one, off the neutral plane (the top of a drafted wall) | differ | differ | sharp: the drafted Surface cut with the top |
| between two drafted Faces at a corner between two drafted walls | differ | differ | sharp: the two drafted Surfaces cut |
| between two drafted Faces tangent along a ruling (a Plane tangent to a Cylinder) | agree: their neutral curves are tangent at the common foot, so both rulings become the one ruling of both drafted Surfaces there, with the length along it kept | – | image: the turned ruling, still tangent |
| between a drafted Face and an undrafted Face tangent to it, where the two image Surfaces cross beside the Edge (at a convex round: a drafted Plane beside the undrafted round on the side of the neutral plane the part narrows towards, a drafted round beside an undrafted Plane on the other side) | differ off the neutral plane, agree on it | differ | sharp: the neighbour is cut back along the curve in which the drafted Surface crosses it. The new Edge leaves the parting Vertex along the parting Edge of the neighbour, so the neighbour gets a corner of angle 0 there and the drafted Face one of a straight angle; the topology stays. **Not built:** the skin seeks each point of the new Edge from the point of the old Edge at its place, where the two image Surfaces touch to second order, and the search there has two symmetric branches and no start that chooses one (`MeetingPoint::at_distances`; `LiftedCurve::reaching` has the same symmetry at corners); the draft fails with `EdgeLost` and the Edge. One rule would build it for every user of the skin: start the search displaced across the old Edge by the reach of the touch, √(2 · gap / \|Δκ\|) (`second_order_reach`), towards the Face the other image enters, at Edges and at corners. It costs a change of the start of the points beside sharp Edges and of the corner points in `skin`, with tests for every row of the tables of Edges |
| the same pairs on the opposite sides of the neutral plane, where the drafted Surface moves away from the neighbour | differ | differ | the image Surfaces do not meet beside the Edge: `EdgeLost` with the Edge |
| between a moved Face and a neighbour at an angle | differ | differ | sharp: the neighbour grows or is cut back to the offset |
| between two moved Faces tangent to each other | agree | – | image |
| between a moved Face and an unmoved Face tangent to it | differ | agree | step |
| between two Faces that are not chosen | agree | – | image: the Edge stays |

### Vertices from the images

**Rule: a Vertex whose images under the maps of all its Faces agree is its image; otherwise it is the point the corners of its Faces end at, each a point at the given distances from the base Surfaces of its Faces.** The rows for steps, for Vertices that split and for Faces that vanish are those of the skin, unchanged ([hollow.md](hollow.md#vertices-that-split), [hollow.md](hollow.md#faces-that-vanish)).

### Faces that vanish

**Rule: a Face whose image keeps no region drops out, and the Faces beside it meet where their images cut: each grows over the gap on its image until it meets the others, and what they meet in is found as for any sharp Edge and any Vertex. A Face that meets only itself across the gap covers it, and its Loop there drops out; where the Faces beside do not meet, the operation fails with what showed the gap.** It is the rule of the skin, stated once for every operation on it with how "no region" is decided ([hollow.md](hollow.md#faces-that-vanish)). Its rows under a local operation, each the one rule:

| The Face | It keeps no region where | The gap is drawn together to | Built |
|---|---|---|---|
| a narrow Face of one Loop of three to five Edges that is no blend (a narrow Face of the profile whose two long Edges meet) | every Edge has moved past the corner opposite | a node: the Faces around meet in one point, or it splits | yes |
| a band between two rings, each one Edge (the chamfer of a bore whose top moves up past it, report 2026-12-09-184437) | its two rings have passed each other: no point of one lies on the side of the other it lay on before | a ring: the Faces across the two rings meet in one ring Edge, the branch of the intersection of their images where the band was | yes |
| the wall of a through hole moved towards its axis by its radius or more | its Surface is turned inside out everywhere | a point per ring: the top and the bottom, which do not meet, each cover the disc inside its ring, and the hole closes | no (table below) |
| a band between two Loops of several Edges | as above | a ring of new Edges with the points where three images meet along it | no (table below) |

A blend is none of these: it is taken out before the operation and built again after it (above), and a blend that no longer fits fails as a blend.

### Rounds and chamfers

**Rule: a round or a chamfer is no Face with a shape of its own. It is the blend of the sharp Edge between its two supports with its cross section, and the Body records it as that (`BlendKind`, set by the operation that builds it). A local operation acts on the solid without the blends that touch what it changes: they are taken out, the sharp Edges under them come back, the operation maps the Faces of that solid, and each blend is built again on its Edge in the result, with its cross section and its name.**

Without the rule the blend would be a Face like any other, with the identity as its image: the changed Face would be cut with the old blend Surface, which was tangent to the place the Face has left, and the result is a crease where it meets it at all and no valid Body where it does not.

**The blends taken out** are the smallest set T of blend Faces of the solid (`BlendKind::Section`, `Corner` and `End`) with:

1. every blend one of whose supports, as the Body records them (below), gets an image other than the identity;
2. every blend that itself gets an image other than the identity (a blend the user chose): its own image is not applied, since it has no shape to move, and it is built again like the others;
3. every blend that shares an Edge with a blend of T: a corner Face and the three blends that meet in it, two blends that meet in a mitre, a blend that stands on another, the end Face of a blend. What one blend makes of the end of another is rebuilt with both.

A local operation whose images other than the identity all lie on blends changes nothing and is refused by its feature (`Parameter.OnlyBlends`): the size of a round is changed in its feature.

**What the Body records of a blend.** The supports of a blend are read from the Body, never recognized: not from the smoothness of its Edges (a chamfer meets its supports in sharp Edges, as it meets the Faces that cap it) and not from names. The Face records its cross section as given (`BlendKind::Section`): the kind of its size and its curve with their courses, not what the blend solved them to, so that a round of a chord width is built again with its width and its ball solved anew on its new Edge ([fillet-profiles.md](fillet-profiles.md), As built). A course is recorded as the course of its run as given, not as the law of the piece of the Face: the control places as shares of the length of the run with their values, how the course goes from one to the next (straight or smooth), whether the run closes, and the part of the run the Edge of the Face covers, from the share at the start of that Edge to the share at its end (`Law::Stretch` over a `RunCourse` of `pm-geometry`). The blend builds every piece with the polynomial of the stretch between the two control places around it, which it reads from that record (`Law::polynomial`): what is recorded and what is built are one course. Each of its Lanes along a contact curve records the side of the blend on which the support across it lies (`BlendSide`, `Lane::blend_side`): left or right of the direction in which the cross section reads, seen from outside the material. That direction is the direction of the chain for the offsets of a chamfer, whose `left` is the distance from the support on the left, and the direction of the blended Edge for a course, which runs over the share of its length from its start; a cross section never needs both, since a chamfer has no course and a circle and a conic are the same on both sides. Every other Lane of the Face records none and is an end of the band: a cap, a mitre, the cross section to the next blend of a chain or to a corner Face, an end Face, a run-out, and a contact curve with another Face across it (the Face beyond an Edge of a support the curve runs on, or a second blend whose contact curve is the same). One side per Lane is the least that makes reading a blend exact for every cross section: which Edges are contact Edges and which are ends, which support each offset of a chamfer belongs to, and from which end a course runs.

The blend sets the side when it sews the Face, on the Lanes along its contact curves where the Face across comes from that support: where the curve lies on the support, and where the support grew over its piece off the support at a mitre of two blends on different supports (`SheetPiece::contacts`). It holds while the Face across the Lane is the support it names, and the topology keeps it by that one rule: a split Edge, a copied Body, a Face replaced on its Edges by its pieces and two pieces of one blend Face merged keep it; a Face removed, a Loop rerouted, two Edges merged, a Lane detached, a Lane moved into a Face of another kind, and two pieces of an Edge merged at a Vertex with different sides clear it. A reversal of the orientation (`reverse_shell`, and with it the reflection of a Body) exchanges left and right: the offsets of a chamfer change places and so does the side of every Lane, so that each support keeps its offset and a course keeps its direction. The skin keeps it on a blend Face that keeps its place, on the image of an Edge that joins it to its support as before; Faces rebuilt from their own Lanes (a closed foot of the offset of a solid, a Face that takes over the Loops of a nested Body) keep theirs. Where a Face records no side on the left or none on the right, what it stands on is not known: every Face around it stands for its supports, so that it is in T wherever a support could move, and taking it out fails (`BlendInTheWay`).

**Reading a blend.** The supports of a blend are the Faces across its Lanes with a side, one Face per side, two different Faces. A band that ends at Vertices has one Loop, in which the Lanes of each side are one run and the ends lie between the runs; a ring has two Loops, each the contact curve of one side. Anything else is no band between two supports, and taking it out fails. Its start is the end at which its Lanes on the right of its direction begin, which run along that direction.

**One run, one band.** The Faces of a course of one run are taken out as one band: two Faces of T are of one run where they record parts of one course and meet at a cross curve, the two Vertices of an end of each, at the same share of the run, inside an open run or anywhere around a closed one. Their band runs from the share 0 to the share 1, its supports are the supports of each, read in the direction of the run, and the sharp Edge under it is one Edge between those two supports from end to end, as the run was before the round: the round split its Edges at the control places, which belong to the round and not to the solid. A Vertex between two Edges of the run on the same two supports carries no shape either and does not come back. Each Face of the band built again keeps the name of the Face of the old run whose part of the run holds the middle of its own part (`name_parts`): where the control places split the run as before, every Face keeps its name. Faces of one run whose supports change along it, and a band that does not reach both ends of its run, are no band between two supports, and taking them out fails.

**Who applies the rule.** The local operations, Move Face, Draft, Dome and the band of Lip, call `OperationsWorld::local_operation` with the Faces they change and their images: it takes T out on a working copy of the World, calls `offset_solid` on the sharp solid and builds T again on its result. The offset of a solid by distances from all of its boundary, Hollow, Thicken and Offset Surface, is no local operation in this sense and keeps calling `offset_solid`, which offsets every Face by definition, a round with its supports; what it builds does not change. The table below had the uniform offset as a row of the rule; it is corrected to say this (row "the offset of a solid").

**The order.** The blends are taken out together, and built again in one operation of the blend, in the order its rounds have: a blend whose support is another blend of T after that one, and of blends that do not depend on each other the larger first (a ball rolls on over a larger round where it cannot over a smaller one). This is the order the blend rebuilds older rounds in (the blend continuation design, the re-blend), by the same function.

**The Edge of a blend in the result** is the set of Edges between the Faces that carry the names of its two supports, which every Face keeps under a local operation. It is that Edge only where the two supports share no other Edge in the solid without the blends; otherwise the blend is in the way (table). Its cross section is the one it had: the radius, the chamfer's measures, and a course by its control places at the same shares of the length of its run, which in the result is that Edge, with their values: the run is read from the end at which the support on the left of the run, as the Faces recorded it, lies on the left of the Edge, the shares 0 and 1 of an open run are its ends, and every other share is the place at that share of its length (`ControlPlace::Along`). The new Faces record the course of the new run, whose shares are those of the old one. Its Faces carry its name, also an end Face the blend makes; the namer of the feature tells Faces of one name apart.

| Situation | Result |
|---|---|
| no blend touches what the operation changes | the operation as it is; nothing is taken out |
| a chosen Face beside a round or a chamfer on one of its Edges | the blend is taken out, the Face moves on the sharp solid, the blend is built again: it follows the Face, tangent to it as before |
| a chosen Face and the round beside it both chosen, or a tangent chain of Faces and rounds chosen | as above: the rounds are in T by rule 1, and their own images are not applied |
| only rounds or chamfers chosen | `Parameter.OnlyBlends` with the Faces |
| rounds that meet in a corner Face, one of them on a changed support | all of them and the corner are taken out and built again (rule 3) |
| a round whose supports stay, mitred with one that is taken out | taken out and built again with it (rule 3) |
| the offset of a solid (Hollow, Thicken of a closed sheet, Offset Surface): no local operation, `offset_solid` as it is | every Face is offset, a round with its supports, and the offset of a round of radius r between supports offset by d is the round of radius r ∓ d between them. This is the special case in which the image of the blend Face is already the blend of the images; it is tested against the general case, the round taken out, the sharp solid offset and the round built again with the radius r ∓ d. Move Face of every Face of a solid is a local operation and builds its rounds again with their radius r (rule 2) |
| the supports of a blend share no Edge in the result (the moved Face has left its neighbour) | `Operation.Offset.BlendLost` with the name of the blend |
| the blend does not fit its Edge in the result (the ball no longer fits, the chain runs out) | the error of the blend, with the name of the blend (`Operation.Offset.Blend`) |
| a blend of T that cannot be taken out (see the stages) | `Operation.Offset.BlendInTheWay` with the blend: the operation is refused rather than built against the old blend Surface |
| a course on a closed run (a round of varying radius all around the rim of a boss) | defined: built again by its control places at the same shares of the closed Edge that comes back. Not built, `Operation.Offset.BlendInTheWay`: the share 0 of a closed run is an arbitrary place (its first Vertex, or the start of the range of a ring Edge alone), which the closed sharp Edge does not have; it needs that place carried to the new Edge, as the image of the place on the old run where the share 0 lay |
| a run whose supports change along it (a round that goes on over a smooth Edge from one pair of Faces to another) | defined: one band over the sharp Edges between each pair of supports, built again as one chain with its course over all of them. Not built, `Operation.Offset.BlendInTheWay`: it needs `unblend` to take the Faces of the run out as one band of several pairs of supports, and the spine to be one chain over the Edges between several pairs of names in the result |
| a course given as a law with the section of a spec instead of by control places (no feature gives one) | defined: the law over the share of the length of its run. Not built, `Operation.Offset.BlendInTheWay`: the Face records the law of its piece, not a course of its run; it needs the law recorded over the whole run, as a course is |
| a concave band whose cap took the whole Edge of a support into its end, so that the sharp Vertex is the other Vertex of that Edge | defined: the whole Edge goes with the band, and its other Vertex is the sharp Vertex. Not built, `Operation.Offset.BlendInTheWay`: a cut back to the other Vertex of the Edge is refused (`sharp_vertex`); it needs that Vertex taken as the sharp Vertex by every Edge that reaches the same end |
| the supports of a blend share an Edge besides the one under it (a second blend between the same two Faces, or a top split by a groove into two pieces of one name, each with an Edge to the same side) | `Operation.Offset.BlendInTheWay` with the blend: the Edges between the two names in the result cannot be told apart |

**Stages.** Taking a blend out is `unblend` of `pm-operations` (`blend/reblend.rs`), which the blend uses to rebuild an older round in the way of a new one; building it again is `blend_again` there, one round of the blend per cross section with mitres where blends meet. Four steps, each complete with its tests before the next:

1. **The rule in the local operation with `unblend` as it was** (built). Bands of a constant circular section between two supports that end at Vertices, where they are capped by a Face or meet another band of T in a mitre that `unblend` brings back to one sharp Vertex (the four rounds of the top of a plate).
2. **`unblend` for chamfers and for ring bands** (built). Every blend is read from what the Body records (above), for every constant cross section alike: a chamfer with its offsets at their supports, a ball of one size with any curve (the arc, a conic, the curvature-continuous section), and a chord width, solved again on its new Edge. A Face that caps a chamfer is no support of it, so moving that Face leaves the chamfer out of T, and the skin grows it up to the moved Face on its Surface. A ring band (the round around the foot or the rim of a boss) comes out as a closed sharp Edge, and the Loop of each support goes around it in the sense of its old Loop: the sense in which the tangent of the sharp Edge points the way of the old Lane, the same rule by which a whole Loop on several bands chooses its first sharp Vertex. Correction of this step: the cross section of a chamfer does not tell its supports, as the step said; the record above does, and the blend did not write it before (its smooth Edges told the contact Edges of a round, but neither those of a chamfer nor the support each offset belongs to). A conic was in the way at step 1 only because it was not tested; it is read and built again like a circle. Still in the way after it: a corner Face, an end Face, a band on another blend of T.
3. **Cross sections with a course** (built). The Faces record the course of their run as given (above), the Faces of one run are one band with one sharp Edge under it, and the blend is built again by its control places at the same shares of the length of the run in the result, with their values, in the direction the record gives; its Faces keep their names by their parts of the run. Correction of step 1: a band capped by a Face ends at the sharp Vertex where the curve of the Edge of each support that arrives at its end meets the Surface of the other support, nearest that end along the curve, on either side of it. Step 1 looked only beyond the end and grew the Edge there, as a convex band cuts the Edges of its supports back; but the Face that caps a concave band takes the end of the band into it, so the Edge between a support and that Face runs past the sharp Vertex up to the band. Taking the band out cuts that Edge back to the sharp Vertex, and the piece beyond goes with the band (`sharp_vertex` in `blend/reblend.rs`); every capped concave band was in the way before (the round between the ball and the side of the cylinder of reports 185126, 185154 and 185232, capped by the end of the cylinder). Correction of this step: it said the values were taken at the same shares of the length of the Edge; a course belongs to its run, the Edges of the blend are pieces of it split at control places, and the Face recorded only the law of its piece, so neither its run nor its control places could be read back. Not built, and in the way: a course on a closed run, whose share 0 is an arbitrary place (the first Vertex of the run, or the start of the range of a ring Edge alone) and has no place on the closed Edge that comes back; a run whose supports change along it, which would be one chain over the Edges between several pairs of names in the result; a course given directly as a law with the section of a spec instead of by control places, which no feature gives; and a concave band whose cap took the whole Edge of a support, so that the cut reaches the other Vertex of that Edge. The table above lists each with what it needs.
4. **Corner Faces, mitres and end Faces** that step 1 does not take out: the sharp Vertex of three supports, a mitre `unblend` does not bring back, the end Face of a blend.

### Regularization

As in [hollow.md](hollow.md) (Computation: the winding number is additive), only valid solids are built:

1. Where R keeps the topology of the solid and runs into nothing, R bounds the result.
2. Where it runs into itself at a feature at inner Loops or at a cavity (`SkinError::LoopsPass`, `SkinError::Crosses`), the solid B is decomposed into B₀ ∓ M; every piece gets the same images, a cap the image of the Face of its foot, and the results are combined by the Boolean (`solid_offset`). A piece every Face of which has the identity as its image is its own result: a hole that a drafted wall runs into is not offset, only subtracted again.
3. Everything else fails with the error of the skin.

The Dome follows the same two computations without the skin, because it changes one Face and no Edge. With F the domed Face, D the dome and T the solid between them, R = ∂B − F + D = ∂B ± ∂T, so w_R = w_B ± w_T: the result is B ∪ T where the dome lies on the side F faces, B − T where it lies in the material. Where D meets no Face of B but the neighbours of F along its boundary, R is embedded and bounds the result: F on the Surface D with its Loop (computation 1). Otherwise the Boolean of B and T is the result, exactly, whatever T meets (computation 2); see [dome.md](dome.md).

### What the rule gives and the skin does not build

The rule defines a result in every row below. The skin builds only raw images that keep the topology, with the changes [hollow.md](hollow.md) lists; the rest fails with the object that shows it and stays open there, for every operation on the skin at once. No feature gets a rule of its own for it.

| Situation | By the rule | Today |
|---|---|---|
| a band between two rings whose image keeps no region and whose Faces across do not meet where it was, each meeting only itself across its ring (the wall of a through hole moved towards its axis by its radius or more) | it drops out, each ring closes on its Face: the hole closes ([Faces that vanish](#faces-that-vanish)) | `SurfaceEnds` with the Face: it needs the decision that the Faces across do not meet within the reach of the gap, where today only no point is found, and a Loop dropped from its Face |
| a band whose Loops have several Edges, or several Faces across a Loop, that keeps no region | it drops out, and the Faces across meet along a ring of new Edges | the error that showed it: it needs the points where three images meet, in their order along the ring |
| the whole raw image is turned inside out (a plate thinner than the distance its top moves into it) | nothing is left | `Collapses` or `LoopsPass` with the object that shows it; an empty result arises only from the Boolean of decomposed pieces |
| an Edge collapses and none of its Faces vanishes (a neighbour that runs out partly: a chamfer a drafted wall narrows to a point) | two Faces exchange their neighbours | `Collapses` with the Edge ([hollow.md](hollow.md), open points 1 and 2) |
| the image of a Face runs into a part of the solid that is no feature at inner Loops (a moved wall that reaches a rib) | the union | `Crosses` with the two Faces |

### One plan, then the Body replaced

Every Body with a chosen Face is planned before the World changes, built new beside the old one, checked for Faces that cut each other, and only then replaces the old one under its name, as in Delete and Patch ([delete-and-patch.md](delete-and-patch.md), section 3). If anything fails, the World is as it was. Bodies without a chosen Face are not touched.

**Names.** Every Face keeps its name: a moved or drafted Face is the same Face on a new Surface, a blend built again carries the name of the blend, and a Face of the band of a run the name of the old Face at the middle of its part of the run (rounds and chamfers above) (the caller of Lip names the Faces of its band, [lip.md](lip.md)). A step Face is named `Side(Edge)` after the Edge it stands on, as in Offset Surface and Hollow. New Edges and Vertices are named by the namer at the end of the feature, from the Faces they lie between. Thus the Edges between Faces that keep their names keep theirs too, and references of later features survive the feature and its suppression.

**Scope.** The chosen Faces are Faces of solids. A Face of a sheet fails with `Parameter.NotSolid`; local operations on sheets are a stage of their own (open points).

## Algorithm

### Reused

- `pm-operations`, module `skin`: the plan in the order of the dimension (`planned`), the points beside sharp Edges (`beside`), the corner points (`corner_point`), steps (`step_plan`, `step_vertex_plan`, `ruled_side` of the module `ruled`), Vertices that split (`split`) and Faces that vanish (`gap`).
- `pm-operations`, module `solid_offset`: the decomposition at Shells and at features at inner Loops, the caps and the Boolean that combines the pieces.
- `pm-geometric-algorithms`: `AtDistance`, `MeetingPoint::at_distances`, `MeetingPoint::leaving_touch`, `LiftedCurve`, `GeometricAlgorithmsSurface::branch_near`, `GeometricAlgorithmsSurface::offset_with_room`.
- `pm-geometry`: `Surface::straight_beyond`, which runs a Surface on straight beside its Face, so that images of Faces tangent where they meet part beyond; `PCurve::affine_image` for the PCurves under μ.
- `pm-face-algorithms`: `crossing_faces` for the check of the new Body.

### New or changed

1. **`FaceImage`** (`pm-operations`, module `skin`, public): the base Surface (none: the old one), the map μ and the distance d of one Face. Constructors `FaceImage::identity()`, `FaceImage::offset(d)` and `FaceImage::onto(surface, map)`. μ is a `Frame2` of `pm-geometry`, the type the kernel has for an isometry of the parameter plane: μ(u, v) = `Frame2::global`((u, v)), and a PCurve is carried by `PCurve::affine_image` with the axes and the origin of the frame. No new type is needed. Invariants of `FaceImage`: the axes of μ lie along the axes of the plane (established by the constructor, which asserts it); the base Surface is regular over the image of the box the Face needs (established by the plan, which fails with `SkinError::SurfaceEnds` otherwise).
2. **`OperationsWorld::offset_solid`** takes `image: impl Fn(FaceId) -> FaceImage` in place of `distance: impl Fn(FaceId) -> f64`. Every caller (Hollow) passes `FaceImage::offset`; there is no second function. Its precondition "not every distance is 0" becomes "not every image is the identity". `OperationsWorld::offset_faces`, which offsets the Faces of a sheet by one distance, is not changed.
3. **`Moving`** (module `skin`) is built from a `FaceImage`: the base Surface run on straight beyond the image of the box of the Face, μ, the distance, the signed distance and the box. `FacePlan::shift`, the move of the parameters that an offset Surface adds, is composed with μ.
4. **`edge_kind`** decides by the rule above (images and normals at the places), in place of `meets_smoothly` and `same_distance`; the image of a Vertex likewise. `beside` takes the image at a place whose images agree and marks it as a touch only where the normals of the image Surfaces agree there. The lever of the comparison of the normals is the longest distance by which the maps move any place of the Edge (`PlaceImages::along`), not the move of the one place: at a place that does not move, the foot of a drafted ruling on the neutral plane, a lever of 0 would make every pair of normals agree and every Edge there a touch. For an offset it is the larger of the two distances, as before.
5. **A piece of a decomposed solid whose every image is the identity** is returned as it is (`solid_offset::regularized`); today every piece is given to the skin, whose precondition excludes it.
6. **The check of the new Body is asked only of what changed.** `FaceAlgorithmsBodyRef::crossing_faces` gets a sibling that takes the Faces to ask about and tests each against every Face it shares no Edge and no Vertex with. The skin passes the Faces whose image is not the identity and the Faces with an Edge or a Vertex that is not its own image: two Faces that keep their Surface and their Loops are the point sets they were, and they did not cut each other in the valid solid. In a Hollow almost every Face has changed, and the answer is that of all pairs.
7. **The smooth closure of Faces** moves from `pm-features` (`SurfacePlacement::smooth_neighbours`) to `pm-oriented-geometry`, the lowest crate that knows `OrientedLaneRef::meets_smoothly`, as an extension of the World: the Faces joined to given Faces through chains of Edges along which their Faces meet smoothly for a lever, in the order they are reached. `SurfacePlacement::smooth_neighbours` (which keeps its split into adjacent and reachable Faces), the view `smooth_neighbours_view` of `pm-api` and Draft call it, all with the lever of today, the diagonal of the box of the Shells of the Faces.
8. **The texts of `Operation.Offset.*`** speak of an offset distance ("the distance is too large for the faces beside it"), which a draft does not have. They are reworded so that they hold for every local operation: the Faces "moved" instead of "offset", "this far" instead of "the distance". The codes and `OperationKind::OffsetSolid` stay: every image is the offset of a base Surface.

9. **`OperationsWorld::local_operation`** (`pm-operations`, module `local`): the rule of rounds and chamfers. It takes the solid, the Faces chosen and the image of each that is no blend, and the names; it computes T (`taken_out`, no geometry), refuses what this step cannot take out, takes T out on a working copy of the World (`unblend`, which returns the round that fails), calls `offset_solid` on the sharp solid, finds the Edges between the names of the supports in each result and builds the blends there (`blend_again`), and copies the results into the World. Errors: `LocalOperationError::OnlyBlends`, `Offset` with the error of `offset_solid`, `Rebuild` with `RebuildError::InTheWay`, `Lost` or `Fails` and the blend Face of the given solid. `draft_faces` calls it and gives no drafted Surface to a blend it is asked to draft. The skin keeps the `BlendKind` of a Face whose image is the identity (`skin::built`), so a round at rest stays a blend for the next operation; the image of any other Face is no blend. In `pm-features` the failures of Move Face and Draft go through one mapping (`local_face::local_failure`), which maps `OnlyBlends` to `Parameter.OnlyBlends` and a rebuild to `Operation.Offset.BlendInTheWay`, `BlendLost` and `Blend` with the names of the blends.

### Tolerances

| Decision | Kind of quantity | Function and tolerance | `Within` |
|---|---|---|---|
| the images of a place agree | lengths, two computed points | `p_a.coincides(p_b, LINEAR_RESOLUTION)` | agree: one point within the resolution |
| the normals at the images agree (step or sharp) | directions, with the lever of the Edge: the longest distance by which the maps move a place of it | `n_a.is_same_direction_within(n_b, lever, LINEAR_RESOLUTION)` | – (a yes or no of the helper) |
| the base Surface is regular over the box | by the kind of the base: `offset_with_room` for an offset, the proof of the sweep for a drafted Surface ([draft.md](draft.md)) | theirs | not regular: `SurfaceEnds`, no Surface is proven there |

The tolerances of the points, branches and corners are those of the skin, unchanged.

## Contracts

`OperationsWorld::local_operation` fails with `LocalOperationError`: `OnlyBlends` where every Face chosen is a blend, `Offset` with the error of `offset_solid` on the solid without T (its objects are those of the given solid, or a sharp Edge brought back under a blend, which the World does not hold and the feature leaves out), and `Rebuild` with the blend Face: `InTheWay` (not taken out at this step, or its supports share another Edge), `Lost` (its supports share no Edge in the result), `Fails` (the error of the blend on the result; its objects are those of the dropped working copy and say only the kind). The features report them as `Parameter.OnlyBlends`, `Operation.Offset.*` as below, and `Operation.Offset.BlendInTheWay`, `Operation.Offset.BlendLost` and `Operation.Offset.Blend` with the name of the blend (`OperationError::Rebuild`). The World is unchanged after a failure.

The offset beneath fails with the errors of the skin and of the offset of a solid, unchanged: `SkinError` (`SurfaceEnds`, `Collapses`, `Steps`, `Crosses`, `VertexSplits`, `LoopsPass`, `EdgeLost`, `Unclosed`) and `SolidOffsetError::Boolean`. The features report them as `OperationFailure { operation: OperationKind::OffsetSolid, error: OperationError::Skin(…) | OperationError::Boolean(…), objects, position }`, with the IDs translated into names (`skin_objects`), as Hollow does; their codes are `Operation.Offset.*` and `Operation.Boolean.*`. The result is a list of solids; it is empty where the Boolean of decomposed pieces leaves nothing. The World is unchanged after a failure.

## Costs

For a solid of F Faces and E Edges, of which c Faces are changed (chosen, or beside a chosen one):

- **The plan, away from the chosen Faces:** both images are the identity, an Edge stored as smooth or between two unmoved Faces is decided without an evaluation, and nothing is searched: O(F + E) entries of the plan.
- **The plan, at the chosen Faces:** per sharp Edge `EDGE_PLACES` + 1 point problems and a trace of the branch, per Vertex at them a corner point (three distances, Newton), per step a ruled Face. O(Edges of the chosen Faces) searches.
- **The new Body:** O(F + E) new objects. This is the largest cost on a large part, and it is a cost in memory as well: nothing of the new Body is shared with the state before the feature. By the measure of the module `arena` in `pm-arena` (6.4 GB for 300 full copies of a World of 20,000 Faces) a Body costs about 1 kB per Face with its Edges, Lanes and Vertices, so a Draft on a part of 2000 Faces adds about 2 MB to the history where the changed Faces alone would add a few kB (open point 1).
- **The check of the new Body:** c · F box tests and an intersection per pair of Faces apart whose boxes meet, instead of F² for all pairs.
- **Decomposed:** per feature at inner Loops a copy of the solid of which the piece is kept (as `solid_offset` builds its pieces today), its plan where an image of it is not the identity, and a Boolean.
- **Blends taken out and built again** (only where T is not empty): a clone of the World, O(1) until written (the arenas share their storage); per blend of T its lanes and three intersections to bring its sharp Edge back; per blend the search of the Edges of the result for the names of its supports, O(E) without allocation; the blend of those Edges, one round per cross section; and a copy of each result from the working copy into the World, O(F + E) per result, the cost of a new Body that the skin already pays once.
- **Memory of the plan:** one `FaceImage` per Face: an analytic Surface by value (at most about 120 bytes) or an `Arc` to a procedural one, the map (a `Frame2`, 48 bytes) and a distance.

A realistic part of the library (2000 Faces, a draft of 40 walls with 4 sharp Edges each) costs 2000 entries of the plan, 160 traces, a copy of the Body, and about 100 changed Faces checked against the rest.

## Tests

- **Unit tests of the rule** (`pm-operations`, module `skin`): every row of the three tables of Edges, with an offset and with a replaced Surface; the step row with distances 1 and 1 + half the linear resolution, which is an image (against the general case: the same Body as with distance 1 on both); a replaced Surface whose map exchanges the axes and one that reverses a sense, each against the same Surface built with the parameters of the old one.
- **The rule replaces the old one:** every existing test of the skin, of Offset Surface, Thicken, Hollow and Delete and Patch builds the same shapes, and every part test of the folders `hollow`, `offset`, `thicken`, `delete` and `delete-face` keeps its snapshot.
- **Identity pieces:** a block with a hole near a wall; the wall moved into the hole: the hole is cut out of the moved block, with the volume by hand.
- **The check of what changed:** against `crossing_faces` over all pairs, the same answer on every operation test of the skin.
- **Rounds and chamfers** (`pm-operations`, module `local`; `pm-features`, Move Face): a side beside a round moved, against the general case (the sharp block moved, then rounded); the round and both its sides chosen (its radius kept); the round alone (`OnlyBlends`); the four rounds of a plate top that meet in mitres, one of their supports moved, T is all four and a bottom round stays a blend, against the general case; no blend touched, against `offset_solid`; a chamfer of two offsets on a moved Face, each offset at its support before and after, by the strips it takes of the other one; a Face that caps a chamfer moved (no support, the chamfer stays), by hand; the ring round on the rim of a cylinder whose top moves, by hand and against the general case; a conic beside a moved side against the general case; a round whose supports share another Edge (`BlendInTheWay`); the uniform offset of a rounded block (the special case) against the general case with the radius r + d. `unblend` (module `blend::reblend`): a chamfer and a ring round taken out bring back the sharp block and the sharp cylinder, with the supports on their sides. The record (`pm-topology`): a split Edge, a copy and a Face replaced on its Edges keep it; a removed Face, a rerouted Loop, merged Edges and a detached Lane clear it across; a reversal and a reflection exchange it with the offsets of a chamfer. Draft (`pm-operations`, module `draft`): a blend on drafted sides built again with its radius, a blend alone (`OnlyBlends`). A round with a course split at a control place, beside a moved side: one band, one sharp Edge, built again with the same course at the same shares against the general case, and the course its Faces record. Part tests: `move-face` (a side beside a round, a round with both its sides, a top past its chamfer, built again), `draft` (a side along tangent with its fillet, a fillet alone), and the reports of a ball and a cylinder under `bugs/report-185…`: the ball moved out and in with its rounds of 8 (against the general case, the ball moved before the round), the end of a cylinder moved with its ring round built again, and the side of the cylinder and the ball moved beside the concave round of 1, 2 at the middle and 6 that the end of the cylinder caps (against the general case, the Face moved before the round, with the names of both Faces of the round).
- **Faces that vanish** (`pm-operations`): the chamfer of a bore raised with the top past it drops out, and the top meets the bore (`local_face_tests`, by hand, also for a band of no width); the gaps of a band (`skin::gap`); Delete and Patch of a chamfer on the rim of a hole and of the round at the foot of a boss give the sharp ring back, and the wall of a blind hole alone does not close (`patch_tests`). Part test `bugs/report-184437-…`: the sleeve of the report with its top and the chamfer of its bore raised by 3, against the closed form.
- **Smooth closure:** a block with a rounded vertical Edge: from one side Face the closure is the side, the round and the other side; a sharp Edge stops it; the result of `SurfacePlacement::smooth_neighbours` is unchanged.

## Found in the kernel

Found while this document was checked against the code, and how each stands now.

1. **A step Face that cuts another Face is a panic, not a failure.** `skin::solid_skin` (`kernel/crates/operations/src/skin.rs`, lines 2541 to 2550) asks `crossing_faces` of the new solid and maps both Faces of the pair back to their sources with an `expect`. A step Face is the image of no Face (`Skin::faces` lists only images), so a pair with a step Face ends in that `expect`. `SkinError::Crosses(FaceId, FaceId)` has no way to name a step either. A Move Face with a step and every Lip can meet it; the failure has to name the step by its Edge. Built: `SkinError::Crosses` names two `SkinFace`s, an image by its Face and a step by its Edge, and `Skin::source` maps a Face of the new solid back to it.
2. **A piece without a moved Face violates the precondition of the skin.** `solid_offset::regularized` (`kernel/crates/operations/src/solid_offset.rs`, lines 447 and 504) gives every piece of a decomposed solid to `skin::solid_skin`, whose plan asserts that not all distances are 0 (`skin.rs`, line 1929). A Hollow whose opened Faces are a hole and both Faces it runs through, on a solid that is decomposed because a wall grows into that hole, reaches it. Read from the code, not run. Built by change 5: such a piece is returned as a copy under the names of the result, and the operation test of a side moved into a hole beside it reaches it.
3. **A stale comment.** `revolve` in `kernel/crates/geometric-algorithms/src/create.rs` (line 1341) says that a curve with no analytic Surface of revolution has no Surface at all; `pm-operations` (module `sweep`) carries such a curve on the sweep Surface about a circle. The comment was corrected before this was built.

## Open points

None. Decided at the sign-off:

1. **The local operations are built on the skin as it is: a new Body,** as Delete and Patch is signed off, about 1 kB per Face of the Body per feature in the history. Building in place (the Faces, Edges and Vertices whose plan is their own geometry keep their IDs, O(changed) time and memory, the decomposed case still built new by the Boolean) changes no shape. It is an optimization of `skin::built` for all its callers that keep distance 0 somewhere (Delete and Patch, Hollow of a piece, the local operations), tested against the new Body, and it is built when a measurement on the largest part of the library with a local operation asks for it.
2. **What the rule gives and the skin does not build** (table above): the collapses without a Face that vanishes (among the old `draft-consumes-neighbour` parts), holes that close, images that run into the solid. There is no rule for them in the features; they fail cleanly with the object until the skin builds it, for all its users at once.
3. **Sheets are a stage after the solids,** when a part needs it; until then `Parameter.NotSolid`. The plan of the skin takes any set of Faces; Draft and Move Face on Faces of sheets follow with `FaceImage` unchanged.
4. **Move Face Translate and Rotate are a later stage of Move Face** ([move-face.md](move-face.md)). They are the rigid motion row of the table of images; the step between a moved Face and an unmoved Face tangent to it is then the ruled Surface between the two images, which is no longer along a normal.

## Links

Linked from [hollow.md](hollow.md) ("The raw offset, object by object"), the bottom-up construction, [delete-and-patch.md](delete-and-patch.md) ("Changes to the skin"), [offset-surface.md](offset-surface.md) (the offset of a drafted Surface), [pattern.md](pattern.md) (sections 8 and 17, the rows of Move Face and Draft) and `README.md` (Move Face, Draft). Still to add with the features that need them:

- [pattern.md](pattern.md), sections 8 and 17: the row for Dome, with its feature.
- `README.md`: Dome and Lip in the list of features, each with its feature.
