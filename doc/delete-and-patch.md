# Delete and Patch

**Status: the principle and the proposals of the open points 1 to 4 of the proposal were signed off on 2026-11-28. Built: the option, the patch of faces beyond inner loops and of disks with corners, and the search for the point of three faces from the middle of the gap (principle 4, decided on 2026-12-08), with which the corner of a vertex blend closes. Open: a decision on the reach of the faces around a gap (open point 1 below), which blocks every patch whose faces meet far beyond their boxes. Refused by decision of the user on 2026-12-08: holes whose faces meet at only a few degrees, a face of a smooth network (open point 3).**

This document specifies the option "Delete and Patch" of the feature Delete Face: the faces are removed and the hole they leave is closed by the faces around it, which grow on their own surfaces. Delete Face itself (the option "Delete") is specified in [surface-features.md](surface-features.md), section "Delete Face and Delete Body"; growing a face on its surface and an edge along its curve in the same document, section "Extend Surface"; the skin and its gaps, which the patch is built on, in [hollow.md](hollow.md). How the code is documented is in [writing-docs.md](writing-docs.md).

## Goal

Delete Face has an option with two values: **Delete** (a solid that loses a face becomes a sheet) and **Delete and Patch**: the body keeps its kind. A solid stays a solid, a sheet stays a sheet with the same boundary. Typical uses: remove a fillet or chamfer and get the sharp edge back, remove a hole, a pocket or a boss, a face of an imported part that is in the way.

It is the same feature with the same references; switching the option keeps them. "Delete and Fill" (a new face that fills the hole) is not part of this. Nor is merging faces into one surface: Freeform rebuilds the surface of each face on its own and keeps every face ([freeform.md](freeform.md)).

## Principle

### 1. Nothing new is defined: the neighbors grow

**Rule: the hole is closed by the faces around it, each on its own surface. Every edge between two of them that ends at the hole grows along its own curve until it meets the surface of a third. Where two of them meet that were not adjacent, the new edge is the intersection of their surfaces; a new vertex is a point where three of their surfaces meet.**

This is the rule of Extend Surface (each face grows on its surface, each edge along its curve as it is defined), with a different end: there the edge stops after a distance, here where it meets another face. No surface and no face is created, so:

- The body has the same faces afterwards, minus the deleted ones. A face that grows keeps its surface, its facing and its name; only its boundary changes.
- The edges and vertices that stay one keep their names; the new edges and vertices get theirs at the end of the feature from the faces they lie between, as for every feature. An edge that a fillet replaced and the patch restores between the same faces gets the name it had.

### 2. Two ways to close, from the one rule

The deleted faces of a body fall into **regions**, the faces that hang together across edges. A region is closed as its shape allows:

- **Every loop it borders lies on one face, as a foot of that face** (a hole, a pocket, a slot, a boss, a column standing in a ball): a foot is a loop that bounds a disc of the surface of its face on the side away from the face ([local-face-operations.md](local-face-operations.md#the-solid-taken-by-its-features), the table of feet; `OrientedFaceRef::disc_loops`). No other face is met; each face covers the disc of its loop on its own surface, and the loop goes. This is how the offset of a solid closes a feature ([hollow.md](hollow.md), the decomposition of the solid; `solid_offset::close_feet`).
- **Its boundary runs over several faces and has vertices** (a fillet, a chamfer, a face with corners, a disk of several faces): the faces around it are drawn together at one node, the gap, and meet there in one point, or in the points every three of them meet in with new edges between them. **Or it is a face of two edges with a different face across each:** a band between two rings, a face of two loops, each one edge without vertices (a fillet or a chamfer on the rim of a cylinder, the round at the foot of a boss), or a lens, a face of one loop of two edges that share their two vertices (the cap of a column where a ball cut it beside its start). The face is drawn together to one edge, along which the two faces across meet, the branch of the intersection of their surfaces near it; the vertices of a lens stay, and one that then carries no shape goes, its two edges merged into one by the rule of the kernel for such vertices (`merge_edges_at`). Both are the rule by which a skin closes a face that vanishes ([hollow.md](hollow.md), "Faces that vanish"; `skin::gap` and `skin::split`), at distance 0: the patch is the skin of the body at distance 0 with the deleted faces as its gaps (`skin::patched`).

A region of any other shape is not built (see "Cases").

### 3. One plan, then one new body

Every region of every body is planned before the world changes. The patched body is built new beside the old one, checked for faces that cut each other, and only then replaces it under its name. If anything fails, the world is as it was; there is no half result (no patch on one region and a hole at another).

### 4. The point three faces meet in is sought from the middle of the gap

**Rule (decided by the user on 2026-12-08): the point three faces of a gap meet in is the point at the distance of each of their surfaces (0 for a patch), found by Newton on the three distances from the middle of the gap: the centroid of the points of the vertices the gap draws together, or the vertex itself where no gap draws it.**

The unknown is a point x, the equations are the signed distances of x from the three surfaces, and the gradient of each is the unit normal of its surface at the foot of x. The first step from a start s is the common point of the three tangent planes at the feet of s, each moved by its distance: it is fixed by the first-order data of the three faces at the places nearest to s, and it is well conditioned where the three normals there are independent. Newton stops with `Singular` where two of them are the same. A fillet touches the plane beside it, and in a smooth network every face touches its neighbours, along the edges that end at the vertices of the hole they leave: at a vertex of the gap two faces that follow each other around it are tangent, two of the three normals of every triple that holds both are the same, and the search has no step there. The vertices of a gap are where the faces beside it touch, so they are the worst starts for exactly the holes that a fillet, a chamfer or a smooth network leaves. The middle is the point that minimises the sum of the squared distances to the vertices of the gap. It lies on none of the boundaries and favours no face, and the faces that do not follow each other around the gap face each other across it, so the normals at its feet are the ones that decide where they meet. It is one start for every gap, whatever its shape and number of vertices; a node of one vertex has the vertex for its middle, which is where the search always started there.

| The three faces of a closed fan | Their point |
|---|---|
| follow each other, and the corner of the middle one ends at a point | that point; nothing is searched |
| follow each other, and that corner has no point | the point at the three distances, from the middle of the node |
| any other three | likewise |
| the search ends in `Singular`, `Unheld` or `NotConverged` | none: a triangulation of the fan with that triple does not exist, and a fan with no triangulation that has a point for each of its triples is `DoesNotClose` |

What the points mean for the fan, which triangulation is taken and where a new edge runs is the rule of [hollow.md](hollow.md), unchanged. The starts before this rule were the vertices of the gap, then the points the corners end at, each tried in turn until one converged: a chain whose order decided which of several roots a triple got. Every operation test and every part test builds the same shapes as before; the counters of the part test of the pebble's cap fall (Newton solves 15827 to 961), because it no longer tries up to eight starts per triple.

## Cases

| What is deleted | Region | Result |
|---|---|---|
| a fillet on an edge of a box, convex or concave | disk with corners, four faces around | the sharp edge, with the name it had: 6 faces, 12 edges |
| a chamfer, symmetric or not | likewise | the sharp edge |
| the cylinder of a through hole | beyond inner loops: one on the top, one on the bottom | the plate without the hole, nothing new |
| the cylinder and the floor of a blind hole | beyond an inner loop of the top | without the hole |
| only the cylinder of a blind hole | a band between the rim at the top and the floor, whose planes do not meet | `DoesNotClose` |
| the top face of a box | disk with corners; no three sides meet in a point | `DoesNotClose` |
| the top face of a frustum (a drafted extrusion) | disk with corners; the sides meet in an apex or a ridge far above the top | `DoesNotClose` today, see open point 1 |
| the corner of a vertex blend alone | disk with corners; the three fillets meet in one point inside the hole, across each other at 60 degrees, and touch the faces beside them at its vertices | the three fillets grown to their meeting point and three new edges from it to the vertices of the hole: the corner of the cube with its fillets rounded sharp, 9 faces, 21 edges, 14 vertices (principle 4) |
| one cap cell of a SubD Body at a corner of valence 3 (a face inside a smooth network) | disk with corners; two caps and two strips across its edges, three more faces at its vertices, all tangent along their edges | `DoesNotClose`, refused by decision of the user on 2026-12-08: the four faces across the edges meet at angles of 2 to 9 degrees, see open point 3 |
| the three fillets and the corner of a vertex blend | disk with corners, six faces around | `DoesNotClose` today, see open point 1 |
| a fillet inside a sheet | as for a solid | the sheet with the same boundary |
| a face at the boundary of a sheet | the hole is open on one side | `OpenWound` |
| all faces of a body | no face around | `DoesNotClose` |
| the round at the foot of a boss, a fillet or a chamfer on the rim of a cylinder | a band between two rings | the sharp ring edge between the two faces across it |
| the cap of a column where a ball cut it beside its start: a disk on the sphere between the side and the start, two edges that share their two vertices | a lens | the side and the start meet again along the circle of the start, and its two vertices go: the whole column, 3 faces, 2 ring edges, no vertex |
| the side, the start and the end of a column standing in a ball | standing on the one loop of the sphere, which reaches beyond it | the whole ball, one face without edges |
| faces of several bodies | per body | each body patched; one failure leaves all as they were |

## Errors of the feature

All are failures of the model, not bugs; each names the face or edge where it was found. Codes `Operation.Patch.*`.

| Error | When |
|---|---|
| `DoesNotClose` (face) | the faces around a deleted face meet neither in one point nor in the points every three of them meet in with edges between them, or no face is left |
| `OpenWound` (face) | a deleted face of a sheet has a boundary edge of the sheet |
| `NotCovered` (face) | the region is neither beyond inner loops nor a disk with corners nor a band between two rings of one edge each (a band whose rings have vertices, a face of three loops) |
| `Crosses` (two faces) | two faces of the patched body that share no edge and no vertex cut each other |
| `SurfaceEnds`, `EdgeEnds`, `Collapses` | a surface or an edge cannot grow as far as the patch needs, or an edge keeps no length (the failures of the skin) |

## Changes to the skin

The patch is the skin at distance 0, every face with the identity as its image; the edges and vertices are decided by the images of their points ([local-face-operations.md](local-face-operations.md#edges-from-the-images-of-their-points)). Three places of the skin did not hold at distance 0; each was changed by the rule it already stated, and every offset, hollow and thicken test builds the same shapes as before:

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
2. **Bands between two rings** (the round at the foot of a boss, a fillet or chamfer on the rim of a cylinder): the region collapses to a curve, not a point; the two faces meet along the intersection of their surfaces. Built on 2026-12-10 with the rule of the skin for every face that vanishes ([hollow.md](hollow.md#faces-that-vanish)): such a band is drawn together to one edge between the faces of its two rings, the branch of their intersection near the band, traced from points of the two surfaces in planes across each ring. Built on 2026-12-10 with the same rule: a lens, a face of one loop of two edges that share their two vertices, drawn together to one edge between them (part of the plan of the Move Face reports). Open: a band whose rings have vertices, or several faces across a ring (`NotCovered`).
3. **Holes between Faces that meet at shallow angles inside them: a Face of a smooth network (a cap cell of a SubD Body). Refused, decided by the user on 2026-12-08.** Such holes stay a documented refusal, `DoesNotClose`; only the search for the point of three Faces was fixed (principle 4), so that holes whose Faces are well separated where they meet, like the corner of a vertex blend, are found. The case is `delete-face/pebble-patched-across-a-cap` of [subd-interop.md](subd-interop.md), an expected failure. The proposal that was made for them, the closure by continuation from the ears, is not built.
   - **The analytic counterpart: the three fillets of a vertex blend** (measured on 2026-12-07, built on 2026-12-08, part test `delete-face/the-corner-of-a-vertex-blend-patched-by-its-three-fillets`). At the corner (10, 0, 10) of a cube of 10, the fillets of radius 2 are the cylinders (y − 2)² + (z − 8)² = 4, (x − 8)² + (z − 8)² = 4 and (x − 8)² + (y − 2)² = 4. With the sphere of the corner deleted alone, the three Faces across its Edges meet in one point inside the hole, (8 + √2, 2 − √2, 8 + √2), across each other at 60 degrees (the triple product of their normals is 1/√2), and nothing limits the reach of a cylinder. At a Vertex of the sphere two of the fillets touch the plane beside them and so each other, the step of Newton is `Singular`; from the middle of the corner the first step is the point itself. The patched body is the cube less the union of the three prisms of the spandrels of the rounds, volume 976.08451518717 against 976.0845151871697 of the kernel (closed form, quadrature and the kernel are three computations; the part test names them).
   - **The cap cell of the pebble** (`delete-face/pebble-patched-across-a-cap`). The deleted Face is one of the three biquintic cells round the corner of valence 3 at the first level of the bottom. Across its Edges lie two caps (across the spokes) and two bicubic strips (across the outer sides), at its Vertices three more bicubic Faces, all tangent along their Edges. The three Faces at the Vertices close there (each three of them meet in the Vertex); the four Faces across the Edges meet inside the hole: solved with unbounded parameters, the four Surfaces have one common point P = (−4.5037, −3.3778, −3.2825), 1.0 mm from the limit point of the corner, at (0.500, −0.749) on the cap across the first spoke, (−0.749, 0.500) on the other cap and (1.332, 0.664) and (0.664, 1.332) on the strips. The normals of the four Surfaces at P are pairwise 1.9 to 9.2 degrees apart and the triple products of three of them are 0.003 to 0.015 (0.71 in the analytic case): the Faces meet, at the shallow angles of the third derivatives, and P is fixed by differences of hundredths of a millimetre.
   - **What stops it today** (measured on 2026-12-08, with the search from the middle of the gap). None of the 42 triangulations of the fan of seven Faces has a point for each of its triples. The corners of four of the seven Faces, the ones across the Edges, end at no point; the triples that need them are searched from the middle, which has no foot on some of the Faces (`Unheld`). Five triples have a point from the middle: four on the contact line of two tangent Faces (the sine of the angle between two of their normals is below 4·10⁻⁷: not a meeting of three) and one a transversal point, 0.27 mm from P. Behind that stand the places measured on 2026-12-07: the box in which the extension of a cap is proven regular (rule B of [nurbs-extension.md](nurbs-extension.md)) ends 6 % and 3 % short of P (0.705 and 0.728 widths against 0.749, at a near fold at u ≈ 0.2 where P lies at u = 0.5, where the extension is regular), the box of the Faces around a gap cuts P (open point 1), and the new Edges between Faces that meet at such angles are not traced (`ClosedFan::diagonal` returns none for two of them). The decision builds none of them.
   - **A refusal as a rule of its own was asked for and not derived** (measured on 2026-12-08). A point of three Faces is determined by their first-order data as far as the three-plane system is conditioned: when each plane moves along its normal by at most τ, the point moves by at most τ · (sin α₁₂ + sin α₂₃ + sin α₃₁) / |n₁ · (n₂ × n₃)|, the sum of the sines of the angles between the three unit normals over their triple product (the columns of the inverse of the matrix of the normals are the cross products over the determinant). This amplification is 3.7 for the three fillets of the vertex blend (sines 0.87, triple product 0.71). For the pebble it is 20 to 25 at the Vertices of the gap, 41 for the transversal point of the search, and at P = (−4.5037, −3.3778, −3.2825) 82 for the three Faces that pass through it within 4·10⁻⁵ mm and 87 to 420 for the three triples that hold the Face 3.4·10⁻³ mm from it. The tolerance the model gives to a point is the node's, at least the linear resolution of 10⁻⁵ mm, and a Vertex holds at most `MAX_LOCAL_TOL` = 10⁻³ mm, 100 times that. By that bound a point of an amplification above 100 would be refused: the corner of the vertex blend (3.7) and the transversal point of the pebble (41) stand, the points on the contact lines of tangent Faces (amplification of 10⁶ and above) fall, and of the triples at P some stand and some fall. That is a rule with no constant of its own, but it does not name the refusal of the pebble: no triangulation of its fan reaches the point where the bound would decide (above), and a bound that did separate the two cases, between 3.7 and 20 at the Vertices, would be a constant fitted to them. The refusal stays what stops the Patch today and is documented as a limit; a rule of its own needs a decision on what a Face may be asked to grow over, open point 1 for the boxes and rule B for the extension of a NURBS Surface, not the conditioning of the planes alone.
   - **Rejected: the closure by continuation from the ears.** An ear is three Faces of the fan that follow each other and meet in the point the corner of the middle one ends at; the new Edge between its two outer Faces is the branch of the intersection of their Surfaces that leaves the ear into the gap, followed on the extensions of the two Faces until it meets the Surface of another Face of the fan. Where the two outer Faces touch at the ear, its direction would be the direction in which the difference of their second fundamental forms vanishes; the reach of a Face would be what the branch needs (a point of an extension counts where its normal lies within π/2 of its normal at the foot on the side), which asks of the extension of a NURBS Surface a regularity at a point that its box cannot give. It would replace the search of `split::triples`, the box of the Faces around a gap and the choice of the end a new Edge is followed from. The user did not take it: whether a hole between Faces that meet at 2 to 9 degrees is to be closed by growth at all is a question of the feature, not of the search, since P is fixed by the third derivatives of the extensions and the Faces that result are creased by those angles.
4. **Growing into the body** (signed off: not in the first stage): a face that runs into a face of the body that is not around the hole fails with `Crosses`.
5. To be added and run for the cases of the table, in particular those of open points 1 and 2.

## Not built

- "Delete and Fill" (a new face over the hole).
- Wounds at the boundary of a sheet (`OpenWound`).
- Bands between two rings whose rings have vertices or several faces across them (open point 2).
- Holes between Faces that meet at shallow angles inside them, a Face of a smooth network (open point 3): refused.
- Growing into faces of the body that are not around the hole (open point 4).
