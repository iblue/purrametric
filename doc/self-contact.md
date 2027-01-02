# A Body that touches itself

This document gives the rule by which the kernel refuses a Body that touches or passes through itself where its topology does not join it: what counts as a contact, what does not, how it is decided and what is not asked. The general check of a Body is described with the function `deep_check` in `pm-analysis`; the check of two loops of one Face is part of it and not repeated here.

## Goal

No feature leaves wrong geometry. A construction that overlooks a place where its result reaches another part of the Body leaves a topology that is whole and a shape that is wrong: a round that comes out behind a thin wall, a moved Face past the hole behind it. Neither a check of the topology nor a check of one object sees that. Refusing the feature is always better than such a Body.

## Principle

The topology says where the objects of a Body meet: a Vertex bounds its Edges, an Edge its Faces. Everywhere else they must be apart. The questions go up the dimensions (Vertex and Vertex, Vertex and Edge, Vertex and Face, Edge and Edge, Edge and Face, Face and Face), and a meeting belongs to the lowest dimension that has it. So a place where two objects are joined answers no question.

An Edge and a Face are asked against themselves as well: no pair of different objects tells that the outline of a slot drawn as one closed spline crosses itself once its wall has been moved by more than half the slot, or that the turns of a coil have grown into each other.

Every feature asks for the Faces it changed, each against all Faces of its Body and each, with its Edges, against itself. An operation changes a sound Body, so the pairs of unchanged Faces stay sound.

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
| An Edge touches, crosses or runs along itself | Contact: the Edge. Its joint at its Vertex, or that of a ring, is none, nor is a turn sharper than the tolerance |
| A Face on a sweep surface, or on the offset of a sweep by a screw, touches or runs through itself | Contact: the Face |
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
5. An Edge is asked against itself once per Body (`self_crossings`). A line, a circle, an ellipse and a helix whose turns lie apart do not meet themselves. Every other Curve is cut into pieces along which its tangent stays within 40° of one direction; two neighbours then run forward together and meet only at their joint, and of the other pairs those whose boxes meet are intersected.
6. A Face is asked against itself where its Surface is a product that says where it meets itself, see below.

A proof and an intersection give the same answer where both decide. The order only saves work.

## A Face against itself

| The Surface of the Face | How it is decided |
|---|---|
| plane, cylinder, cone, sphere, torus | It never meets itself within a period |
| extrusion, ruled along a direction | It meets itself along lines in the direction. Where both sheets end at one place, as at a plane, the Edges there cross, which the question of the Edge tells. Nothing is asked of the Face |
| sweep surface | One that a screw carries by its section, as in the next row, but where that reaches the axis or half a turn around it. Every other by the sections of its path ([sweep.md](sweep.md), section 8), for the Face alone: the sweep feature asks it of a whole profile, a Face that is moved later brings its own. Asked where the profile moves through its plane to one side |
| offset of a sweep by a screw | By one section: a screw keeps the distance r of a point from the axis and g = h − c · φ (h the height, φ the angle about the axis, c the rise per radian). The Surface is the curve (r, g) over u for every v, and meets itself where that curve meets itself moved by whole turns, 2π · c. This holds for a profile in any plane |
| offset of a tube | It is a tube again: a circle about its path, in the plane across it, has its radius for a normal. The offset is built as the sweep of the larger or smaller circle and is decided as one |
| any other offset, loft, blend, NURBS, subdivision surface | Not asked, see "What is not found" |

A Move Face or a Hollow asks the Edges of the new Faces earlier, before it sews them (`loop_crossings`), and refuses with the error of the offset (`LoopsPass`), as it does for two loops that pass each other. What only the check at the end finds is `Check.RunsThroughItself` with the name of the Edge or the Face.

The features refuse and do not build the union. No path for it exists that could be used: the same ring drawn as two splines, whose wall is two Faces, is refused as well. It would take the intersection curve of a Surface with itself, a cut of the Face along it into pieces that are free of themselves, a choice of the pieces that bound the union, and names for them.

## Cost

Over all part tests of the repository the check adds about half to the instructions of the kernel, over the slowest of them it doubles them. The largest parts are the enclosures of round Surfaces that follow a law, which are not cut from the enclosure of their parent as those of the other Surfaces are, and the pairs near a common Vertex, which no proof separates. Of this the questions of an Edge and a Face against themselves are small: 1.6 % of the instructions of all part tests.

## What is not found

- Two Faces that share an Edge or a Vertex and cut each other along a closed Curve inside both. The pair is not intersected.
- A Face that cuts itself on a Surface not asked above: the offset of a loft, of a round of changing radius or of a sweep that is neither a tube nor a screw, lofts, blends, NURBS and subdivision surfaces themselves, and an extrusion whose two sheets end at different heights. Where the cut runs out across an Edge that then crosses itself, the Edge tells it. An Edge of such a Face that runs through the Face it bounds tells nothing, as the pair is not asked.

  A general proof was tried: the Face is cut until every cell is one-to-one (the normals and tangents of each cell within a cone) and every two cells that are not neighbours lie apart. It needs 165 cells on average and, given 2¹⁵ pairs per Face, does not decide 96 of the 1645 part tests, mostly where cells of a fit, a narrow strip or a pole touch. It is too dear for a check at the end of every feature and would refuse sound Bodies.
- Two Edges without a common Face that lie on each other from a shared Vertex on and part before either ends, if nothing else of the Body meets there. The intersection of the two Curves reports such a stretch as one touch, which is taken for the one at the Vertex.
