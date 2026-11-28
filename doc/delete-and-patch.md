# Delete and Patch

**Status: the principle and the proposals of the open points 1 to 4 of the proposal were signed off on 2026-11-28. Built: the option, the patch of faces beyond inner loops and of disks with corners. Open: a decision on the reach of the faces around a gap (open point 1 below), which blocks every patch whose faces meet far beyond their boxes.**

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
| the corner of a vertex blend alone | disk with corners; the fillets meet the faces beside it tangentially | `DoesNotClose`, see open point 3 |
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
3. **The corner of a vertex blend alone:** the fillets around it meet the faces beside them tangentially at its vertices, and the point the three fillets meet in is not found from there. Not investigated yet.
4. **Growing into the body** (signed off: not in the first stage): a face that runs into a face of the body that is not around the hole fails with `Crosses`.
5. To be added and run for the cases of the table, in particular those of open points 1 and 2.

## Not built

- "Delete and Fill" (a new face over the hole).
- Wounds at the boundary of a sheet (`OpenWound`).
- Bands between two rings (open point 2).
- Growing into faces of the body that are not around the hole (open point 4).
