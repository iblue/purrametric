# Tools along the Edges of a Body

**Status: Lip/Groove built, Pipe Cut not built.** This document records what the two features of the earlier code base that carry a cross section along Edges of a Body, Lip/Groove (`lip`) and Pipe Cut (`pipeCut`), have in common, why they do not share one construction, and which pieces of the kernel both build on. The features themselves are specified in [lip.md](lip.md) and [pipe-cut.md](pipe-cut.md); how the code is documented is in [writing-docs.md](writing-docs.md).

## Goal

Old part files that use either feature open with the result they had, by features of the kernel that follow one rule each, not by a port of the old construction.

## The candidate principle and why it does not hold

The obvious common principle is: **a tool is the sweep of a cross section along the chain of Edges, combined with the Body by a Boolean.** For the pipe cut the cross section is a disc of radius r (the tool a tube with balls at its ends), for the lip a rectangle w × h standing on the rim Face (the tool a band extruded along the normal of the rim). The earlier code base built both this way. The kernel has every piece for it (the sweep, `GeometricAlgorithmsCurve::sweep_along`, the Boolean). It is rejected for both features, for two reasons.

**The swept tool is not the shape the feature means.** It agrees with it only where the Body is square to the tool:

| Feature | Where the tool differs from the rule | Consequence in the earlier code base |
|---|---|---|
| Pipe cut, at a Vertex of the chain | the zone within r of the Edges is the union of the tubes and of the balls at the Vertices; as a solid tool that is a union of pieces that touch along whole circles by construction (a tube and the ball at its end; the two tubes of a tangent joint) | the pieces were cut one after the other, with rules for which ball is needed and a correction of the tangents of the tubes at joints |
| Pipe cut, radius beyond a bend of the Edge | the tube folds over itself: no solid | built for some radii by chance, refused for others, and the built ones changed under a rigid motion of the part ([pipe-cut.md](pipe-cut.md#goal)) |
| Lip, beside a wall that does not stand along the normal of the rim | the side of the extruded band stands along the normal and leaves the wall along the chain | a kink along the chain |
| Groove, beside such a wall | a feather of the wall, of thickness 0 at the rim, is left between the band and the wall, or the band has to reach past the chain to cut it away | a margin without a principle: the band reached 0.5 · min(w, h) past the chain and past its ends (`GROOVE_PAST`), so that a groove ends that far beyond the neighbouring wall at a reflex corner ([lip.md](lip.md#translation-of-old-files)) |
| Lip and groove on a rim that is not planar | the extrusion along one normal is not the band moved along its normals | refused (`lipFace`) |

**The Boolean would have to find again what the construction knows.** The bottom of the band is the rim Face, its inner side lies on the wall where the wall stands along the normal, the end circle of a tube lies in the end Face of its Edge: Faces on each other, Edges on each other and tangencies along whole curves, each placed exactly by the construction and each to be recovered by tolerance. The kernel builds from what an operation knows and asks only about the rest (the bottom-up construction, Principle, rule 3: knowledge stays topology). The earlier code base had to hand its union the list of the walls a lip stands on.

Neither reason is that a Boolean cannot have Faces on each other: it can, and a boss extruded from a sketch on a Face is that case. The reasons are that the tool is the wrong shape off the square case, and that both features have a rule that needs no tool.

## The two rules

The two features share the picture (a cross section along Edges) but not the rule:

- **Pipe Cut is a distance rule.** What remains are the points of the Faces at a distance of at least r from the Edges. The tube and the balls are only the cells of the boundary of the zone within r; they are not united and not trimmed against each other. They are imprinted into the Faces by the arrangement, and the distance decides which piece remains.
- **Lip/Groove is a local face operation.** The band of the rim Face beside the chain moves along its normal by +h or −h, every other Face stays: Move Face of the band ([local-face-operations.md](local-face-operations.md), [move-face.md](move-face.md)). The walls continue on their own Surfaces up to the moved band, and step Faces stand between the band and the rest of the rim. The feature adds one step before it: the band is split off the rim along the curve at the distance w from the chain.

Neither rule needs a Boolean of a tool that lies on the Body.

## Shared pieces of the kernel

| Piece | Used by | State |
|---|---|---|
| The tube of radius r about a Curve: the circle in the normal plane swept along it (`GeometricAlgorithmsCurve::sweep_along`: a Cylinder about a Line, a Torus about a Circle, a sweep Surface otherwise) | Pipe Cut | exists for every spine a `SweepMotion` takes: a Line, a Circle, an Ellipse and a NURBS curve without weights, the last in no plane only over a range whose tangent cone is narrower than a right angle (a longer Edge is carried in pieces). The data of a traced intersection are such a NURBS curve. No spine yet: a Curve on a Surface (the image of an Edge on an offset, a contact curve of a blend) and a rational NURBS curve (a conic of two analytic Surfaces), see [pipe-cut.md](pipe-cut.md#open-points) |
| The proof that a curve carried along a spine does not fold (`SweepMotion::plane_crossing`) | Pipe Cut (the circle); Draft (the ruling, [draft.md](draft.md)) | exists (used by the sweep) |
| The joint rule at a Vertex (`FaceAlgorithmsVertexRef::joint`) | both: where a chain continues tangentially | exists |
| The curve at a distance across a Surface (`Offsets`, `GeometricAlgorithmsPCurve::offset_on`) and the table of the new Vertices at the ends of a moved Edge (`extend_edges`) | Lip | built: the table is lifted out of `extend_edges` into `moved_end` (crate-private in `pm-operations`), which both call with a signed distance; the band is `OperationsWorld::split_band`. The wall of a thin feature is the same rule in the plane of a sketch ([thin-features.md](thin-features.md)) |
| The arrangement (participants, imprinting) | Pipe Cut | exists, private to `pm-operations`: the operation lives there |
| The local face operation (`OperationsWorld::local_operation` with an image per Face) | Lip, with Move Face and Draft | built: the three things the Lip needs of it ([lip.md](lip.md#what-the-lip-needs-of-the-skin)), the rule of steps at a Vertex of four Faces, a failure instead of a panic where a step Face cuts another Face, and the cells of its naming callback by their IDs |
| The resolution of a list of chosen Edges (`Regeneration::resolve_edges`), the failure without one (`ParameterError::NoEdges`), and in the UI the Edges of solids among the selection (`selectedSolidEdges`) | both | built with the Lip |

## Links to add

Added.

- [surface-features.md](surface-features.md), section Extend Surface: a link to [lip.md](lip.md), which uses the same table for the ends of a band.
- [hollow.md](hollow.md): a link to [lip.md](lip.md) as a user of the offset of a solid with steps at every Edge of a band.
- [sweep.md](sweep.md): a link to [pipe-cut.md](pipe-cut.md) as a user of the tube about an Edge.
