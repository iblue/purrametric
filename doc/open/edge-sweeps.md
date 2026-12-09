# Tools along the Edges of a Body

**Status: draft, not signed off.** This document records what the two features of the earlier code base that carry a cross section along Edges of a Body, Lip/Groove (`lip`) and Pipe Cut (`pipeCut`), have in common, why they do not share one construction, and which pieces of the kernel both build on. The features themselves are specified in [lip.md](lip.md) and [pipe-cut.md](pipe-cut.md); how the code is documented is in [writing-docs.md](../writing-docs.md).

## Goal

Old part files that use either feature open with the result they had, by features of the kernel that follow one rule each, not by a port of the old construction.

## The candidate principle and why it does not hold

The obvious common principle is: **a tool is the sweep of a cross section along the chain of Edges, combined with the Body by a Boolean.** For the pipe cut the cross section is a disc of radius r (the tool a tube with balls at its ends), for the lip a rectangle w × h standing on the rim Face (the tool a band extruded along the normal of the rim). The earlier code base built both this way. The kernel has every piece for it (the sweep, `GeometricAlgorithmsCurve::sweep_along`, the Boolean), and it is rejected for both features, for reasons that follow from where the tool lies:

| Feature | Where the tool lies against the Body | What the Boolean gets | Consequence |
|---|---|---|---|
| Pipe cut | the tube about an Edge meets the end Faces of the Edge in its own end circle (an end Face perpendicular to the Edge contains the circle); at a Vertex of two chosen Edges the balls of both ends lie on one Sphere, and the tube of each is tangent to that Sphere along its end circle; the crease between two tubes ends exactly on the third Edge of the corner (on a cube, the poles of the corner lie on the vertical Edge) | Faces lying on each other (the two hemispheres), Faces touching along whole circles (tube and ball), a Vertex of the tool on an Edge of the Body: at every Vertex of every chain | a Boolean that has to settle tangencies it was given by construction; a union of tubes and balls before it, with the same tangencies among the tools |
| Pipe cut, radius beyond a bend of the Edge | the tube folds over itself | a self-intersecting tool | no defined result; the earlier code base built it by chance (see [pipe-cut.md](pipe-cut.md#goal)) |
| Lip | the bottom of the extruded band lies on the rim Face, its inner side on the wall along the chain, its ends on the neighbouring walls | Faces lying on each other at every Face of the tool but the top and the outer side | the result depends on the Boolean's handling of coincident Faces everywhere, not at an exception |
| Groove | the band must reach past the chain into the open so that no wall of thickness 0 remains along the chain; the earlier code base let it reach 0.5 · min(w, h) past the chain and past its ends (`GROOVE_PAST`) | a margin without a principle | the groove ends 0.5 · min(w, h) beyond the neighbouring wall at a reflex corner (see [lip.md](lip.md#translation-of-old-files)) |

In both features the tool is placed exactly on the Body by construction, so that the Boolean has to recover by tolerance what the construction knew exactly. That is the opposite of what the construction should hand on.

## The two rules

The two features share the picture (a cross section along Edges) but not the rule:

- **Pipe Cut is a distance rule.** What remains are the points of the Faces at a distance of at least r from the Edges. The tube and the balls are only the cells of the boundary of the zone within r; they are not united and not trimmed against each other. They are imprinted into the Faces by the arrangement, and the distance decides which piece remains.
- **Lip/Groove is an offset rule.** The band of the rim Face beside the chain moves along its normal by +h or −h, every other Face stays. The offset of a solid with a distance per Face (`OperationsWorld::offset_solid`) builds it: the walls continue on their own Surfaces up to the moved band, and step Faces stand along the normal where the band meets the rest of the rim.

Neither rule needs a Boolean of a tool that lies on the Body.

## Shared pieces of the kernel

| Piece | Used by | State |
|---|---|---|
| The tube of radius r about a Curve: the circle in the normal plane swept along it (`GeometricAlgorithmsCurve::sweep_along`: a Cylinder about a Line, a Torus about a Circle, a sweep Surface otherwise) | Pipe Cut | exists for every spine the sweep takes; a Curve on a Surface that is no helix (the Curve of an intersection) is no spine yet (`SweepError::UnsupportedPath`) |
| The proof that a circle about a spine does not fold (`SweepMotion::plane_crossing`) | Pipe Cut | exists (used by the sweep) |
| The joint rule at a Vertex (`FaceAlgorithmsVertexRef::joint`) | both: where a chain continues tangentially | exists |
| The curve at a distance across a Surface (`Offsets`, `GeometricAlgorithmsPCurve::offset_on`) and the table of the new Vertices at the ends of a moved Edge (`extend_edges`) | Lip | exists; the table has to be lifted out of `extend_edges` into a function both use |
| The arrangement (participants, imprinting) | Pipe Cut | exists, private to `pm-operations`: the operation lives there |
| The offset of a solid with a distance per Face | Lip | exists; its naming callback has to name Faces and steps by their IDs as well (see [lip.md](lip.md#algorithm)) |

## Links to add

- [surface-features.md](../surface-features.md), section Extend Surface: a link to [lip.md](lip.md), which uses the same table for the ends of a band.
- [hollow.md](../hollow.md): a link to [lip.md](lip.md) as the second user of the offset of a solid with a distance per Face.
- [sweep.md](../sweep.md): a link to [pipe-cut.md](pipe-cut.md) as a user of the tube about an Edge.
