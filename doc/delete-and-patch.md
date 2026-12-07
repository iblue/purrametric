# Delete and Patch

**Status: the principle and the proposals of the open points 1 to 4 of the proposal were signed off on 2026-11-28. Built: the option, the patch of faces beyond inner loops and of disks with corners. Open: a decision on the reach of the faces around a gap (open point 1 below), which blocks every patch whose faces meet far beyond their boxes, and one on the closure of a hole between tangent faces (open point 3, measured on 2026-12-07, a proposal that is not signed off), which blocks every patch whose faces meet at shallow angles: the corner of a vertex blend alone, a face of a smooth network.**

This document specifies the option "Delete and Patch" of the feature Delete Face: the faces are removed and the hole they leave is closed by the faces around it, which grow on their own surfaces. Delete Face itself (the option "Delete") is specified in [surface-features.md](surface-features.md), section "Delete Face and Delete Body"; growing a face on its surface and an edge along its curve in the same document, section "Extend Surface"; the skin and its gaps, which the patch is built on, in [hollow.md](hollow.md). How the code is documented is in [writing-docs.md](writing-docs.md).

## Goal

Delete Face has an option with two values: **Delete** (a solid that loses a face becomes a sheet) and **Delete and Patch**: the body keeps its kind. A solid stays a solid, a sheet stays a sheet with the same boundary. Typical uses: remove a fillet or chamfer and get the sharp edge back, remove a hole, a pocket or a boss, a face of an imported part that is in the way.

It is the same feature with the same references; switching the option keeps them. "Delete and Fill" (a new face that fills the hole) is not part of this.

## Principle

### 1. Nothing new is defined: the neighbors grow

**Rule: the hole is closed by the faces around it, each on its own surface. Every edge between two of them that ends at the hole grows along its own curve until it meets the surface of a third. Where two of them meet that were not adjacent, the new edge is the intersection of their surfaces; a new vertex is a point where three of their surfaces meet.**

This is the rule of Extend Surface (each face grows on its surface, each edge along its curve as it is defined), with a different end: there the edge stops after a distance, here where it meets another face. No surface and no face is created, so:

- The body has the same faces afterwards, minus the deleted ones. A face that grows keeps its surface, its facing and its name; only its boundary changes.
- The edges and vertices that stay one keep their names; the new edges and vertices get theirs at the end of the feature from the faces they lie between, as for every feature. An edge that a fillet replaced and the patch restores between the same faces gets the name it had.

### 2. Two ways to close, from the one rule

The deleted faces of a body fall into **regions**, the faces that hang together across edges. A region is closed as its shape allows:

- **Every loop it borders lies on one face, as an inner loop of that face** (a hole, a pocket, a slot, a boss): no other face is met; each face covers the disc of its loop on its own surface, and the loop goes. This is how the offset of a solid closes a feature at inner loops ([hollow.md](hollow.md), the decomposition of the solid; `solid_offset::close_feet`).
- **Its boundary runs over several faces and has vertices** (a fillet, a chamfer, a face with corners, a disk of several faces): the faces around it are drawn together at one node, the gap, and meet there in one point, or in the points every three of them meet in with new edges between them. This is the rule by which a skin closes a face that vanishes ([hollow.md](hollow.md), "Faces that vanish"; `skin::gap` and `skin::split`), at distance 0: the patch is the skin of the body at distance 0 with the deleted faces as its gaps (`skin::patched`).

A region of any other shape is not built (see "Cases").

### 3. One plan, then one new body

Every region of every body is planned before the world changes. The patched body is built new beside the old one, checked for faces that cut each other, and only then replaces it under its name. If anything fails, the world is as it was; there is no half result (no patch on one region and a hole at another).

## Cases

| What is deleted | Region | Result |
|---|---|---|
| a fillet on an edge of a box, convex or concave | disk with corners, four faces around | the sharp edge, with the name it had: 6 faces, 12 edges |
| a chamfer, symmetric or not | likewise | the sharp edge |
| the cylinder of a through hole | beyond inner loops: one on the top, one on the bottom | the plate without the hole, nothing new |
| the cylinder and the floor of a blind hole | beyond an inner loop of the top | without the hole |
| only the cylinder of a blind hole | a band between the rim at the top and the floor | `NotCovered` |
| the top face of a box | disk with corners; no three sides meet in a point | `DoesNotClose` |
| the top face of a frustum (a drafted extrusion) | disk with corners; the sides meet in an apex or a ridge far above the top | `DoesNotClose` today, see open point 1 |
| the corner of a vertex blend alone | disk with corners; the three fillets meet in one point inside the hole, across each other at 60 degrees, and touch the faces beside them at its vertices | `DoesNotClose`: the point is not found from the vertices of the gap, see open point 3 |
| one cap cell of a SubD Body at a corner of valence 3 (a face inside a smooth network) | disk with corners; two caps and two strips across its edges, three more faces at its vertices, all tangent along their edges | `DoesNotClose`: the four faces across the edges meet in one point inside the hole, at angles of 2 to 9 degrees, and four steps of the rule fail at such angles, see open point 3 |
| the three fillets and the corner of a vertex blend | disk with corners, six faces around | `DoesNotClose` today, see open point 1 |
| a fillet inside a sheet | as for a solid | the sheet with the same boundary |
| a face at the boundary of a sheet | the hole is open on one side | `OpenWound` |
| all faces of a body | no face around | `DoesNotClose` |
| the round at the foot of a boss, a fillet on the rim of a cylinder | a band between two rings | `NotCovered`, see open point 2 |
| faces of several bodies | per body | each body patched; one failure leaves all as they were |

## Errors of the feature

All are failures of the model, not bugs; each names the face or edge where it was found. Codes `Operation.Patch.*`.

| Error | When |
|---|---|
| `DoesNotClose` (face) | the faces around a deleted face meet neither in one point nor in the points every three of them meet in with edges between them, or no face is left |
| `OpenWound` (face) | a deleted face of a sheet has a boundary edge of the sheet |
| `NotCovered` (face) | the region is neither beyond inner loops nor a disk with corners (a band between two rings) |
| `Crosses` (two faces) | two faces of the patched body that share no edge and no vertex cut each other |
| `SurfaceEnds`, `EdgeEnds`, `Collapses` | a surface or an edge cannot grow as far as the patch needs, or an edge keeps no length (the failures of the skin) |

## Changes to the skin

The patch is the skin at distance 0. Three places of the skin did not hold at distance 0; each was changed by the rule it already stated, and every offset, hollow and thicken test builds the same shapes as before:

- **An image at distance 0 is the edge itself.** A face that moves by exactly 0 keeps its surface, and every edge on it keeps its curve and its tolerance; before, an intersection curve on a curved face became a curve on the surface, measured anew.
- **Both edges of a corner across a gap keep an image:** each runs on along its curve until it reaches the face beyond the other edge, and the corner ends where the two meet. Before, such a corner had no point; at distance 0 every edge at a gap is an image.
- **The new edge between two faces that become neighbours** starts where they cut more steeply; they are tangent at an end where their normals are parallel within the tolerance of the edge over its length. Before, the test was whether points moved by the offset distance along both normals land at one place, which at distance 0 holds for any two normals. Where the two points of the edge are one, the faces meet only in that point, and no edge is traced.

## Interfaces

- **Operation:** `OperationsWorld::delete_and_patch_faces(faces) -> Result<Vec<BodyId>, PatchError>` in `pm-operations` (module `patch`), beside `delete_faces`.
- **Feature:** `DeleteFaceFeature` has `option: DeleteFaceOption` with `Delete` and `Patch`; the regeneration calls one of the two operations (`OperationKind::DeleteAndPatchFaces`, `OperationError::Patch`).
- **Protocol:** `FeatureSpec::DeleteFace { faces, option }`, `DeleteFaceOption` `delete` / `patch`.
- **File:** `deleteFace` has `option`; it is written only for `patch`, and a file without it means `delete`, so existing parts load and save unchanged.
- **UI:** on the page of Delete Face the choice "Delete" / "Delete and patch" under the faces, a new feature starting with "Delete"; labels and error texts in the i18n (en, de). The preview stays "Full".

## Costs

Per region beyond inner loops its feet and per foot its face rebuilt. For the other regions the plan of the skin of the whole body at distance 0: O(1) per face and edge away from the gaps (every edge is its own image), and at each node per corner a point problem, per triple of faces around it a point, per triangulation of the fan its new edges. Then the new body, O(objects of the body), and its check for faces that cut each other, O(faces²) box tests and an intersection per pair of faces apart whose boxes meet.

## Open points

1. **The reach of the faces around a gap (decision needed).** Around a gap a point counts only within the reach of each of its faces: the box of the face with the feet of the vertices of the gap, widened by the longest offset distance (`vertex_points` in `skin.rs`). It was made for offsets: the faces at the two ends of a long gap may meet again far from the part (report 221452). At distance 0 the reach is the box alone, and a patch whose faces meet beyond their boxes is not closed: the apex of a frustum, the corner of a cube where three fillets and a vertex blend were. Without the bound, the frustum closes (pyramid, and the hip roof over a rectangle, where the turned-over test rejects the other triangulation), but report 221452 fails, and the vertex blend has two triangulations that turn no face over: the corner of the cube, and the far corners of the cube with the ends of the fillets. A reach "unbounded for a patch" would be a second case in that decision. **Proposal:** one rule replaces the bound for both: *each edge at the gap ends at the meeting with a third face that lies nearest to its old end along its curve* (the rule of section 1). It explains the long gap of 221452 (the far meeting is not the nearest), picks the corner of the cube over the far corners, and lets the apex count. Cost: per side of the fan the parameters of all points of three faces on it; the bound and its room go. To be built only after sign-off, and checked against every offset test.
2. **Bands between two rings** (the round at the foot of a boss, a fillet or chamfer on the rim of a cylinder): the region collapses to a curve, not a point; the two faces meet along the intersection of their surfaces. Proposal: draw such a band together to one edge between the faces of its two rings, the branch of their intersection near the band, traced from points of the two surfaces in planes across the band. Not built.
3. **Holes between Faces that touch at the Vertices of the gap and meet at shallow angles inside it: the corner of a vertex blend alone, a Face of a smooth network (a cap cell of a SubD Body).** The findings were measured on 2026-12-07 with prototypes that are not kept; the proposal at the end is not signed off.
   - **The analytic counterpart: the three fillets of a vertex blend.** At the corner (10, 0, 10) of a cube of 10, the fillets of radius 2 are the cylinders (y − 2)² + (z − 8)² = 4, (x − 8)² + (z − 8)² = 4 and (x − 8)² + (y − 2)² = 4. With the sphere of the corner deleted alone, the three Faces across its Edges meet in one point inside the hole, (8 + √2, 2 − √2, 8 + √2), across each other at 60 degrees (the triple product of their normals is 1/√2), and nothing limits the reach of a cylinder. The point of three Faces around a gap is sought by Newton from the Vertices of the gap and from the points the corners end at (`split::triples`); at a Vertex of the sphere two of the fillets touch the plane beside them and so each other, the step is `Singular`, and from the middle of the corner the same Newton converges (the two unit tests of `patch_tests.rs` on the vertex blend). This case is a defect of the point search, not a limit of the geometry.
   - **The cap cell of the pebble** (`delete-face/pebble-patched-across-a-cap` of [subd-interop.md](subd-interop.md)). The deleted Face is one of the three biquintic cells round the corner of valence 3 at the first level of the bottom. Across its Edges lie two caps (across the spokes) and two bicubic strips (across the outer sides), at its Vertices three more bicubic Faces, all tangent along their Edges. The three Faces at the Vertices close there (each three of them meet in the Vertex); the four Faces across the Edges have to meet inside the hole, and no triple of them has a point. The geometry has one: solved with unbounded parameters, the four Surfaces have one common point P = (−4.5037, −3.3778, −3.2825), 1.0 mm from the limit point of the corner, at (0.500, −0.749) on the cap across the first spoke, (−0.749, 0.500) on the other cap and (1.332, 0.664) and (0.664, 1.332) on the strips; the other points where three of the four meet need the extension of a cap beyond 1.19 widths. The normals of the four Surfaces at P are pairwise 1.9 to 9.2 degrees apart and the triple products of three of them are 0.003 to 0.015 (0.71 in the analytic case): the Faces meet, at the shallow angles of the third derivatives, and P is fixed by differences of hundredths of a millimetre. The patch does not find P, in four steps, each of which fails on its own:
     1. **The reach of the extension of a cap (rule B of [nurbs-extension.md](nurbs-extension.md)).** The box in which the extension of the first cap is proven regular reaches 0.769 widths in u and 0.705 in v beyond the cell, that of the other cap 0.728 in u and 0.785 in v; P lies 0.749 beyond the Edge on both, 6 % and 3 % beyond the box. The box ends where the normal of the extension has turned by 90 degrees from its normal at the side, at u ≈ 0.2 and v ≈ −0.71, a near fold (the sine of the angle between S_u and S_v falls to 0.07 to 0.09 along the extension and does not reach 0 up to 2 widths). The near fold lies farther out where u is larger (v ≈ −1.16 at u = 0.5), and at P the normal has turned by 18 degrees only: the extension is regular where P lies, and the box takes the weakest place of the side.
     2. **The reach of the Faces around the gap (open point 1).** The test of the box of each Face with the feet of the Vertices of the gap cuts all four triples with P.
     3. **The point search of three Faces.** From the Vertices of the gap and from the points the corners end at, none of the four triples converges (`NotConverged`, `Singular`, `Unheld`); with the reach scaled by 1.3, from the middle of the deleted Face one of the four does; from a start placed at P all four find P.
     4. **The new Edges between Faces that meet at such angles.** With 1 to 3 lifted by prototypes (the reach scaled by 1.3, the test of the box of the gap left out, a start at P), all four triples have P and the split of the fan still fails with `VertexSplits`: for the new Edge between the cap and the strip that touch at the end of a spoke, from that Vertex to P (at 6.7 degrees), and for the one at the other spoke, `ClosedFan::diagonal` returns none. Which of its conditions fails was not looked at.
   - **What it is.** Not the limit the earlier description gave (the Faces around the cap meet in no point): they meet in one. It is a defect of the general path, in four places, that shows where the Faces around a gap touch at its Vertices and meet at shallow angles inside it. The second is open point 1, the first a decision of rule B (one box for a side), the third and the fourth belong to the split of the fan.
   - **Proposal (not signed off): the closure by continuation from the ears.** An ear is three Faces of the fan that follow each other and meet in the point the corner of the middle one ends at. The new Edge between its two outer Faces is the branch of the intersection of their Surfaces that leaves the ear into the gap. Its direction at the ear is the cross product of the two normals where they cut (not parallel within the tolerance of the Edge over its length, as the split tells now) and, where they touch, the direction in which the difference of their second fundamental forms vanishes (at most two directions, the one between the two Edges of the gap at the ear is taken, and none or two there is a failure of the fan; none where the form is definite: the two Faces meet in the ear only). The branch is followed on the extensions of the two Faces until it meets the Surface of another Face of the fan; that meeting is the next Vertex, and the first meeting along the branch is the one taken. The reach of a Face is what the branch needs: a point of an extension counts where its normal lies within π/2 of its normal at the foot on the side, the criterion by which the extension is proven regular, asked at that point instead of for the box. The point of three Faces is then found on a curve, by a search along it, not by Newton from points where two of the Faces touch. It replaces the three-distance search of `split::triples`, the box of the Faces around a gap in `vertex_points` (the "nearest meeting along the curve" of open point 1) and the choice of the end a new Edge is followed from in `ClosedFan::diagonal`. For a hole in a NURBS network it asks of the extension a regularity at a point, which the box of rule B cannot give: either the domain of a NURBS Surface becomes a region, which every reader of `domain` would see (some 225 calls in the kernel, of Surfaces and Curves), or a second query beside it is asked along a curve. Cost: one branch per ear and the crossings of each with the extensions of the other Faces of the fan (O(k) intersections of a curve with a Surface for a fan of k ≤ 8 Faces, where the search has O(k³) point problems of three Faces now), the second derivatives of two Faces at each ear, and for NURBS the results of the proof per piece kept with the Surface (not measured).
   - **Before building.** Whether a hole between Faces that meet at 2 to 9 degrees is to be closed by growth at all is a question of the feature, not of the search: P is fixed by the third derivatives of the extensions, and the Faces that result are creased by those angles.
4. **Growing into the body** (signed off: not in the first stage): a face that runs into a face of the body that is not around the hole fails with `Crosses`.
5. To be added and run for the cases of the table, in particular those of open points 1 and 2.

## Not built

- "Delete and Fill" (a new face over the hole).
- Wounds at the boundary of a sheet (`OpenWound`).
- Bands between two rings (open point 2).
- Holes between Faces that touch at the Vertices of the gap and meet at shallow angles inside it (open point 3).
- Growing into faces of the body that are not around the hole (open point 4).
