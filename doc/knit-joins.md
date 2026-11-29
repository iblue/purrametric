# Knit: joins by identity, and what is checked beside them

Status: signed off and built (2026-11-28). Measured after: Knit in 214933 builds the solid in 0.3 s (was a failure after 4.7 s); with a Knit added to 214707, about 1 s. What remains is the boundary check itself, mostly two edges at the corners of the join against the fill (about 0.2 s each).

## Goal

Knitting sheets whose boundary edges are copies of each other costs nothing worth measuring, and it does not fail. A fill made by meowNURBS has its edges on the very curves and ranges of the edges it fills; knitting it back to the body it fills is the common case. Today that knit takes 4.7 s (native) in bug report 214933 and then fails as `IntersectionFailed.Tangential`. In 214707 it "takes ages" in the app.

## Principle

**What a join makes neighbours is not intersected along the join.** Two boundary edges of different sheets that are the same edge (the same curve by value, the same range, their ends within the sum of the vertices' tolerances, start with start) are joined by identity: the pair of counterparts is known without a section being computed. Two faces that a join makes neighbours, leaving it on different sides (their directions into the faces at the middle of the join not the same within the tolerance over the size of the faces), meet along it by the topology. Near the join they lie within the tolerance of each other over a band as wide as the join is close to tangent (tol / sin θ). Over that band an intersection decides nothing, because any two points of it lie on both surfaces within the tolerance. So neighbours are checked by their boundaries: each edge of one against the other face, and each vertex against it, as for every pair. Faces that are not neighbours are intersected with each other as now.

The rule follows from what a crossing of two neighbours away from their join looks like: its curve leaves the faces through an edge of one of them (seen by the edge against the other face), or it is a ring inside both faces.

## Cases

| Pair | Today | Proposed |
|---|---|---|
| Two edges that are the same edge (also in the boolean) | curve × curve section, edge × face sections along both rims | the section known by identity, its curves on the faces of the partner the partner's lanes |
| Two boundary edges that lie on each other otherwise (other curves, split ranges) | sections | sections, unchanged |
| Two faces that share a joined edge | face × face with the edge as a known branch | edges and vertices of each against the other face only |
| Two faces that share a joined edge and leave it on the same side (folded back onto each other, e.g. a sheet mirrored onto itself) | face × face | face × face, unchanged: they are no neighbours that continue each other |
| Two faces that share only a vertex of a joined edge | face × face | edges and vertices of each against the other face only |
| Two faces that share nothing, boxes overlapping | face × face | face × face, unchanged |
| A vertex that coincides with a corner of a face | projection onto the surface, then the loops | on the rim at once (the vertices answer) |

## Limit

A ring along which two neighbouring faces cross inside both (a bump of one through the other, touching neither boundary) is not seen. A knit that should fail on it succeeds, and the result is a solid whose faces cross. This is the price of the check being cheap. Removing the limit would take the intersection to decide the band about a nearly tangent join (below).

## Cost

Pairing the identical edges: one box tree over the boundary edges, O(e log e), and a comparison of curves by value per candidate pair. Every neighbour pair saves its face × face intersection: in 214933, 4.6 s of the 4.7 s.

## Why not in the intersection

The join in 214933 is a G2 edge of the fill against a plane. The fill meets the plane's tangent there within 4.7 µrad (its continuity is solved in least squares, not exactly), so the known branch is a crossing (`Transversal`), not a touch. With the intersection's tolerance of 2e-5 the surfaces lie within it of each other over a band about 4 mm wide. The search drops pairs only in the strip about a *tangential* known branch, where the distance follows its second order. Here it has none, and it halves the band down to 38,000 pairs. At a candidate where the normals do become parallel, no tangential known branch explains the touch, and it fails as `Tangential`.

Letting any known branch explain such a candidate (tried) removes that failure, but the search then runs on through the band: 8.9 s for that pair, 3.5 s each for two sphere × fill pairs at the corners, and it ends in `NotConverged`. Deciding the band would take the strip generalized from the second order to the first two orders of the gap across a known branch, g₁·s + ½·g₂·s² (g₁ the sine of the angle across, signed), verified only as far as that model grows away from the branch. That is a change to the core of the traced intersection with effects on every boolean, and it is kept as a separate, later step.

## Effect on the boolean

The identity of copied edges is an answer of the table, so the boolean takes it too (a mirror or a pattern merged into its original, a body united with its copy). The curves of a section on the faces of the partner are then the partner's own lanes, exact, where a computed curve is a fit: on the loft of bug report 151941 a computed one lay 1e-9 beyond the rim of the loft's parameter range, the lane exactly on it. That changes the failure of its Fillet 4, in a touch within the tolerance that is not resolved yet, from Operation.Blend.Unclosed to Operation.Blend.ConsumesBody; why it ends there is not analysed.
