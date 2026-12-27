# Knit: joins by identity, and what is checked beside them

Status: signed off and built (2026-11-28); the extension to copies within the tolerance (below) is signed off and built (2026-12-06). Measured after: Knit in 214933 builds the solid in 0.3 s (was a failure after 4.7 s); with a Knit added to 214707, about 1 s. What remains is the boundary check itself, mostly two edges at the corners of the join against the fill (about 0.2 s each).

## Goal

Knitting sheets whose boundary edges are copies of each other costs nothing worth measuring, and it does not fail. A fill made by meowNURBS has its edges on the very curves and ranges of the edges it fills; knitting it back to the body it fills is the common case. Today that knit takes 4.7 s (native) in bug report 214933 and then fails as `IntersectionFailed.Tangential`. In 214707 it "takes ages" in the app.

## Principle

**What a join makes neighbours is not intersected along the join.** Two boundary edges of different sheets that are the same edge (the same curve by value, or as a map within the tolerance, see below; the same range, their ends within the sum of the vertices' tolerances, start with start) are joined by identity: the pair of counterparts is known without a section being computed. Two faces that a join makes neighbours, leaving it on different sides (their directions into the faces at the middle of the join not the same within the tolerance over the size of the faces), meet along it by the topology. Near the join they lie within the tolerance of each other over a band as wide as the join is close to tangent (tol / sin θ). Over that band an intersection decides nothing, because any two points of it lie on both surfaces within the tolerance. So neighbours are checked by their boundaries: each edge of one against the other face, and each vertex against it, as for every pair. Faces that are not neighbours are intersected with each other as now.

The rule follows from what a crossing of two neighbours away from their join looks like: its curve leaves the faces through an edge of one of them (seen by the edge against the other face), or it is a ring inside both faces.

## Cases

| Pair | Today | Proposed |
|---|---|---|
| Two edges that are the same edge (also in the boolean) | curve × curve section, edge × face sections along both rims | the section known by identity, its curves on the faces of the partner the partner's lanes |
| Two boundary edges that lie on each other otherwise (other curves, split ranges) | sections | sections, unchanged |
| Two faces that share a joined edge | face × face with the edge as a known branch | edges and vertices of each against the other face only |
| Two faces that share a joined edge and leave it on the same side (folded back onto each other, e.g. a sheet mirrored onto itself) | face × face | face × face, unchanged: they are no neighbours that continue each other |
| Two faces that share only a vertex of a joined edge | face × face | edges and vertices of each against the other face only |
| Two faces that share only a corner and are linked there through the faces between them, by joins that end at that corner (the faces across a corner where four sheets meet) | face × face | edges and vertices of each against the other face only |
| Two faces that share nothing, boxes overlapping | face × face | face × face, unchanged |
| A vertex that coincides with a corner of a face | projection onto the surface, then the loops | on the rim at once (the vertices answer) |

**Around a corner.** Where sheets of one face each meet at a corner, the faces across it lie in different sheets that share no edge and no vertex, only the place. They are neighbours all the same: every join that ends at the place links the faces at its two sides, and what is linked there, directly or through others, is one fan. A smooth surface made of patches (a SubD body taken apart by Unknit, sheets modelled one by one) has a common tangent plane at every such corner, where the surfaces of the faces across it touch: an intersection finds no end of the band there and fails as `NotConverged`. In the round trip of all part tests through Unknit and Knit this was the reason for 130 of 152 bodies that could not be knit again. Two faces that lie on each other at a common edge (folded back) are no neighbours through a corner either, and two sheets that only touch at a point, with no join there, are intersected as before.

## Smooth edges

An edge stores whether its faces join tangentially along it. A body whose faces were knit together stores it like one that was built in one piece, or an operation that reads it (a Hollow with a smooth opening, Move Face along tangent faces) would treat the same shape in two ways. Joining cannot know it: it pairs boundary edges by their curves and says nothing about the faces beside them. So every joined edge is measured once the faces are in one body, by the rule an import uses: the normals of the two faces at places along the whole edge, against the tolerance of the edge over the size of the faces. With a tolerance of its own, this comes after the edges have their own tolerances again; before that, a bend within the gap would count as smooth.

## Limit

A ring along which two neighbouring faces cross inside both (a bump of one through the other, touching neither boundary) is not seen. A knit that should fail on it succeeds, and the result is a solid whose faces cross. This is the price of the check being cheap. Removing the limit would take the intersection to decide the band about a nearly tangent join (below).

## Cost

Pairing the identical edges: one box tree over the boundary edges, O(e log e), and a comparison of curves per candidate pair (O(1) by value for most kinds, O(poles) for two NURBS curves). Every neighbour pair saves its face × face intersection: in 214933, 4.6 s of the 4.7 s.

## Why not in the intersection

The join in 214933 is a G2 edge of the fill against a plane. The fill meets the plane's tangent there within 4.7 µrad (its continuity is solved in least squares, not exactly), so the known branch is a crossing (`Transversal`), not a touch. With the intersection's tolerance of 2e-5 the surfaces lie within it of each other over a band about 4 mm wide. The search drops pairs only in the strip about a *tangential* known branch, where the distance follows its second order. Here it has none, and it halves the band down to 38,000 pairs. At a candidate where the normals do become parallel, no tangential known branch explains the touch, and it fails as `Tangential`.

Letting any known branch explain such a candidate (tried) removes that failure, but the search then runs on through the band: 8.9 s for that pair, 3.5 s each for two sphere × fill pairs at the corners, and it ends in `NotConverged`. Deciding the band would take the strip generalized from the second order to the first two orders of the gap across a known branch, g₁·s + ½·g₂·s² (g₁ the sine of the angle across, signed), verified only as far as that model grows away from the branch. That is a change to the core of the traced intersection with effects on every boolean, and it is kept as a separate, later step.

## Effect on the boolean

The identity of copied edges is an answer of the table, so the boolean takes it too (a mirror or a pattern merged into its original, a body united with its copy). The curves of a section on the faces of the partner are then the partner's own lanes, exact, where a computed curve is a fit: on the loft of bug report 151941 a computed one lay 1e-9 beyond the rim of the loft's parameter range, the lane exactly on it. That changes the failure of its Fillet 4, in a touch within the tolerance that is not resolved yet, from Operation.Blend.Unclosed to Operation.Blend.ConsumesBody; why it ends there is not analysed.

## Copies within the tolerance

**A copy that went through a sketch is the same edge.** A sketch holds a curve in its plane: the Convert of an edge projects it along the normal, so the copy differs from the edge by the distance the edge lies beside that plane, and the sketch placed on a face of the body does not take that away. An edge that is an intersection curve of two faces lies beside the plane of one of them by the tolerance of its fit (6e-9 mm in bug report 2026-12-06-190312, the cut end of three fused tubes), so its copy is never equal by value. Taken as different, the edge of the body and the rim of the loft that starts from it were intersected with each other's faces, a curve lying along the rim of a face over its whole length, which the intersection of a curve with a surface does not resolve: `Operation.Boolean.IntersectionFailed.NotConverged`. The loft was unbuildable whatever its connectors were.

**Rule: two curves are the same edge's curve where they are equal by value, or are the same map within the tolerance, as their definitions show it.** The tolerance is the sum of the tolerances of the two edges, like every comparison of two objects. The maps are shown to agree for two NURBS curves that are polynomial, of the same degree, periodicity and knots (to the parameter resolution) and whose control points, and for a periodic one its windings, lie within the tolerance of each other: the difference of the two maps is the curve whose control points are the differences, and the basis functions are not negative and sum to 1, so it is nowhere longer than the longest of them (twice over one period of a periodic curve, where a control point and its winding both count).

| Pair of curves | Same edge's curve | Why |
|---|---|---|
| equal by value (any kind) | yes | as before |
| two NURBS curves, same degree, periodicity and knots, polynomial, control points and windings within the tolerance | yes | the bound above |
| two NURBS curves on other knots or of another degree (the same shape on a refined knot vector), or with weights | no | not decided; as before |
| every other pair (lines, circles, ellipses, curves on surfaces) | no, unless equal by value | not decided; they are intersected in closed form, so a copy that is not equal costs time, not a failure |

The comparison is `Curve::equals_within`, used by `EdgeRef::is_same_edge_as`. Measured on all part tests: the Mirror of bug reports 212632 and 224856 does 60 % fewer projections (6709 to 2407 and 11097 to 3121), the mirrored edges on the mirror plane being copies within the tolerance; the volume and area of every body are unchanged within 1e-9 of their values. Part test `bugs/a-loft-added-at-the-cut-end-of-tubes-whose-section-edges-copy-the-body-edges` holds the loft of the report.
