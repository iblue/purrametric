# A Body that touches itself

This document gives the rule by which the kernel refuses a Body that touches or passes through itself where its topology does not join it: what counts as a contact, what does not, how it is decided and what is not asked. The general check of a Body is described with the function `deep_check` in `pm-analysis`; the check of two loops of one Face is part of it and not repeated here.

## Goal

No feature leaves wrong geometry. A construction that overlooks a place where its result reaches another part of the Body leaves a topology that is whole and a shape that is wrong: a round that comes out behind a thin wall, a moved Face past the hole behind it. Neither a check of the topology nor a check of one object sees that. Refusing the feature is always better than such a Body.

## Principle

The topology says where the objects of a Body meet: a Vertex bounds its Edges, an Edge its Faces. Everywhere else they must be apart. The questions go up the dimensions (Vertex and Vertex, Vertex and Edge, Vertex and Face, Edge and Edge, Edge and Face, Face and Face), and a meeting belongs to the lowest dimension that has it. So a place where two objects are joined answers no question.

Every feature asks for the Faces it changed, each against all Faces of its Body. An operation changes a sound Body, so the pairs of unchanged Faces stay sound.

## What is a contact

| The Body | Answer |
|---|---|
| A Face runs through a Face it is not joined to | Contact: the Edge of either that ends the cut, or the two Faces where the cut is closed |
| An Edge lies on a Face it does not bound, a wall of no thickness | Contact: the Edge and the Face |
| Two Faces joined along one Edge lie on each other beside it | Contact: an Edge of the one in the other, or a Vertex of the one on an Edge of the other |
| An Edge runs through a Vertex or an Edge it is not joined to | Contact: the two |
| Two loops of one Face cross at a Vertex of one | Contact: the Vertex on the Edge of the other |
| Two loops of one Face touch at a point or cross away from the Vertices | Asked elsewhere, Lane against Lane |
| The Faces around one Vertex form more than one fan, so that the Body hangs together in that point alone | Not manifold. The operation that would make such a Vertex tells it: a blend as `NotManifold`, a Boolean as `Unresolved` where a Shell is pinched. A Vertex the Body had before with more than one fan is no fault of the feature. A sheet is separated there instead: each fan gets a Vertex of its own |
| An Edge leaves a Vertex along another Edge or a Face that the Vertex bounds too, and stays within the tolerance until the two part | No contact: the stretch belongs to the Vertex |
| An Edge lies on such an Edge or Face first and then turns off | Contact |
| An intersection fails, so that nothing tells whether two objects meet | Refused as undecided, with a code of its own |

The last row is on purpose: an undecided question is no proof that the Body is sound.

## A stretch that belongs to a Vertex

Two objects that part from a shared Vertex along a common tangent stay within the tolerance over a stretch that can be hundreds of tolerances long. Where the distance grows as c · sⁿ over the length s, the stretch ends at the distance c · sⁿ with the slope n · c · sⁿ⁻¹. The length times the slope is n times the distance reached there. So a stretch belongs to the Vertex if its length times the sine of the angle at its far end is at most three times the width of the meeting at the Vertex; three is the order of a section that continues its support with its curvature. A stretch along which an Edge lies on the other object before it turns off is much longer than that against the slope at which it ends. One that reaches the other end of the Edge never parts.

The rule measures where the stretch ends and not at the Vertex, because the Curves are fitted within the tolerance: over a stretch that short, their curvature at the end is that of the fit.

## How it is decided

1. The boxes of the Faces, Edges and Vertices give the pairs that can meet.
2. Two Faces that are not joined are tried to be proven apart by their enclosures (`EnclosedFace::is_apart_from`). What bounds two such Faces is not asked either.
3. An Edge is tried to be proven apart from a Face (`EnclosedSurface::is_apart_from_curve`). The Edges asked against one Face share its enclosure. Between an analytic Curve and an analytic Surface the closed form comes first, as it costs less.
4. Only what is not proven apart is intersected.

A proof and an intersection give the same answer where both decide. The order only saves work.

## Cost

Over all part tests of the repository the check adds about half to the instructions of the kernel, over the slowest of them it doubles them. The largest parts are the enclosures of round Surfaces that follow a law, which are not cut from the enclosure of their parent as those of the other Surfaces are, and the pairs near a common Vertex, which no proof separates.

## What is not found

- Two Faces that share an Edge or a Vertex and cut each other along a closed Curve inside both. The pair is not intersected.
- A Face that cuts itself.

  A sweep decides both for its own Faces before it builds them, from the motion of its profile ([sweep.md](sweep.md), section 8). They stay open for what is built on such a Face later: an offset or a shell of a tube whose turns lie closer to each other than twice the thickness.
- Two Edges without a common Face that lie on each other from a shared Vertex on and part before either ends, if nothing else of the Body meets there. The intersection of the two Curves reports such a stretch as one touch, which is taken for the one at the Vertex.
