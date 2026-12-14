# The corner of chamfers

**Status:** the flat corner is built since the corner face of chamfers (`chamfer_corner` in `pm-operations`); the choice of the mitre for a chamfer, and the rule that a translated chamfer asks for it, were decided on 2026-12-13 while building without the user, to be confirmed ([fwpart-compatibility.md](fwpart-compatibility.md), "Decided while building without the user").

## Goal

What a chamfer builds where its chamfers end together at a vertex, so that a chamfer made in this application builds what CADFS builds, and a chamfer translated from the earlier application keeps the body that application built.

## Rule

Two chamfers that end at a vertex and share a face there meet in their mitre: the line along which their two planes cut each other, from the point where their contact lines meet on the shared face. That is the general case at every vertex where chamfers end together.

A vertex is a **closed corner** where three chamfers of one convexity end and every sharp edge at the vertex is one of them. At a closed corner the three mitres meet in the one point of the three chamfer planes, and the chamfer builds there, by its choice `corner`:

- **Face** (the default): a flat triangle through the three points where the contact lines meet pairwise on the three faces at the vertex. It cuts off the point of the mitres; each band loses the triangle of its mitre beyond the corner.
- **Mitre:** nothing more; the corner stays sharp, in the point of the three planes.

Four or more chamfers that close a corner have no plane through the points where their contact lines meet, except by chance. A flat corner is not defined there, so under Face such a vertex is refused, under Mitre the chamfers cut each other in the mitres of every two neighbours.

For three equal chamfers of width w on three faces at right angles to each other, the triangle removes w³/12 more than the mitre: of the box of side w at the corner the mitre leaves the solid a + b ≥ w, b + c ≥ w, a + c ≥ w, of volume w³/4, the triangle the tetrahedron a + b + c ≥ 2w, of volume w³/6.

## Cases

| At the vertex | Face (default) | Mitre |
|---|---|---|
| two chamfers that share a face, another sharp edge at the vertex not cut | the mitre of the two | the same |
| three chamfers of one convexity, every sharp edge at the vertex cut (a closed corner) | the triangle through the three meetings of the contact lines | the three mitres, meeting in the point of the three planes |
| four or more chamfers of one convexity, every sharp edge cut | refused, `Unsupported.Vertex` | the mitres of every two neighbours |
| three or more chamfers, another sharp edge at the vertex not cut | the mitres of every two neighbours | the same |
| chamfers of both convexities | the two convexities in two rounds, in the order of the blend (`MixedOrder`) | the same |

## What the reference and the earlier application build

- **CADFS** builds the triangle: in the part `00857889` of the library ([library-goal.md](library-goal.md)), a block chamfered on every edge, each of its eight corners is a triangle in the plane through the points at the chamfer distance on each two faces of the corner.
- **The earlier application** builds the mitre at every vertex where its chamfers end together. Measured with its kernel (`tools/fwpart_compat/earlier.mjs`): a block of 20 × 10 × 5 whose three edges at one corner are chamfered by 1 has 983.25, the mitre (the triangle gives 983.1667); the tutorial part `tut-chamferAll`, a cube of 40 chamfered by 3 on every edge, has 62002.0, against 61984.0 with the triangle, eight times 3³/12.

## The rule for translated parts

A chamfer translated from the earlier application asks for the mitre, so that the part keeps the body it had. A chamfer made in this application builds the triangle of the reference; the page of the chamfer keeps the corner of a chamfer it edits and does not offer the choice, as it keeps the body a translated fillet reads its tangential edges from.

## Where it is built

- `pm-operations`: `CornerStyle::Mitre` in `BlendOptions::corner` builds no corner face (`chamfer_corners` in the module `chamfer_corner`, `sphere_corner` in the module `trace`).
- `pm-features`: `ChamferCorner` on `ChamferFeature` (`with_corner`, `corner`), passed to the blend as its corner style.
- `pm-api` and `pm-protocol`: the field `corner` of the chamfer in the file, written only for the mitre, and in the protocol (version 99).
- `pm-fwpart`: the translation of an old `chamfer` asks for the mitre.

Tests: the blend's mitre at three chamfers (`the_mitre_is_still_asked_for_explicitly_at_three_chamfers`); the block chamfered on every edge with both corners, against the volumes above, and the lid of the block, where only two chamfers meet at each corner and the choice changes nothing (`chamfer_tests.rs`); the translation of three chamfered edges at a corner against the earlier kernel's 983.25 (`pm-fwpart`); the part tests `chamfer/three-edges-at-a-corner` (the triangle) and `chamfer/three-edges-at-a-corner-with-a-mitre`.
