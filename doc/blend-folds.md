# Blends around an arc that bends more tightly than they are wide

**Status:** built for circular arcs between two blends, for rounds and for chamfers of all measures, and for a ring that folds inside. Any other fold is refused ([Open](#open)), as too big only where that is proven ([When a blend is too big](#when-a-blend-is-too-big)).

## Goal

A chain runs over an arc whose radius is smaller than the blend is wide on the inner side: the rim of a plate with corners of radius 3, rounded or chamfered by 4. Along the arc the contact point on the top then lies beyond the axis of the arc and runs backwards, and the band there folds over itself. The blend exists all the same: the bands of the straight Edges beside the arc meet each other, as they do at a sharp corner.

## Principle

**A blend takes away what the cross sections at all places of its chain take away together.** At one place of an Edge that is what lies between the Edge and the ball for a round, and the triangle of the point of the Edge and both contact points for a chamfer. The Faces of the blend are the boundary of the union of these over the chain. Along a concave Edge the same holds for what the blend fills.

Where the cross sections of two places overlap, the outer one is the boundary, and where both boundaries come to the same point the bands meet in a sharp Edge. Nothing else decides where a band ends at a fold: no Boolean, no search for the shape that closes.

What follows from it:

- The parts of the band that run backwards lie inside the union, and so do the parts of the bands beside the arc between their contact Curves' crossing and the joint. They go.
- Nothing jumps at the size at which the fold begins. There the contact Curve of the arc on the inner side is a point, and as the size grows, that point opens into the end of the band of the arc below the Face and the crossing of the contact Curves beside it on the Face, with the sharp Edge between them.
- What the blend takes away never falls as its size grows, since every cross section of the smaller blend lies in that of the larger.
- A contact point beyond the axis is a point of the continued Face like any other. That it lies there is no reason to refuse the blend.
- The arc that an older, smaller round leaves in a chain is an arc like any other. With the upper front Edge of a cube rounded by 1, a chamfer of 3 by 2 of the vertical Edge beside it goes on over the arc of the round and along the upper Edge of the side. The round is not taken out for it, which is done only where a blend fails on the Body as it is ([An older round in the way](chamfer-lengths.md#an-older-round-in-the-way)). A chamfer that is to end at the round is asked for without the Edges that go on tangentially.

The other way to read the size was to end the chain at the joint before the arc, with a wall or a flat end Face. It is not taken where the chain goes on beyond the arc: at the size of the arc the shape would jump, from a chain that runs around the corner to one that stops before it.

## Cases

| Arc | What happens |
|---|---|
| A circle between two blends of the chain, both Faces beside it turned about its axis | The band is a cone for a chamfer, a lemon torus or a sphere for a round. It ends in its apex on the axis, and the blends beside it meet in a sharp Edge from there to the crossing of their contact Curves. |
| The same, and the contact point lies beyond the axis by no more than ten times the linear resolution | Refused, `Blend.Unsupported.Fold`: the apex and the crossing are closer to each other than the shortest Edge. |
| The same, and the contact Curves of the blends beside the arc do not cross, as at the half circle of a slot narrower than twice the size | Refused, `Blend.Unsupported.Fold`. |
| The same, and a blend beside the arc folds itself, or touches another Face on the side of the fold | Refused, `Blend.Unsupported.Fold`. |
| An arc of any other Curve between two blends of the chain | Refused, `Blend.Unsupported.Fold`: the shape exists, its trim is not built ([Open](#open)). |
| A hollow of one side about a joint of the chain, tighter than the ball, so that the bands before and behind it touch different flanks of it | Refused, `Blend.Unsupported.Fold` ([A hollow tighter than the ball](fillet-radius.md#a-hollow-tighter-than-the-ball)). |
| An arc of any Curve at an end of the chain, with a blend on its other side | Refused, `Blend.Unsupported.Fold`: that blend goes on into the Face that ends the arc. Not built ([Open](#open)). |
| A closed Curve on which only a part bends more tightly than the blend is wide, as the rim of a slanted hole, and both contact Curves run forward everywhere | The band meets itself in a sharp Edge between two points inside it ([A ridge inside a closed band](fillet-centres.md#a-ridge-inside-a-closed-band)). |
| A closed Edge that bounds a Face alone, and the contact Curve on that Face goes forward nowhere | Refused, `Blend.TooBig`. The rim of a rod of radius 5 has no chamfer of 6 on its top. |
| Any other Curve alone in its chain on which the blend folds | Refused, `Blend.Unsupported.Fold` ([Open](#open)). |

## When a blend is too big

`Blend.TooBig` says that the shape asked for does not exist, at the size asked for. A fold says so only on a closed Edge or chain that bounds a Face alone, where the blend goes forward on that Face at no place. From every point of the Face the nearest one of the Edge is then no farther than the contact point there, so the cross sections take the whole Face away together, and nothing is left of the contact Curve on it. Everywhere else the refusal is `Blend.Unsupported.Fold`, which says nothing of the size:

| | What closes the blend all the same |
|---|---|
| The blend goes forward somewhere on the chain | the cross sections there, which take away what the folded ones leave open |
| The Edge has ends, and the chain goes on beyond one | the blend beyond it |
| The Edge has ends, and the chain does not go on | the Faces that stand across it there: they can end the cross sections before their contact points come to the axis. A pocket whose floor is cut off by the outline of the part has, around a corner of radius 1.5, floor for 1 only; a chamfer of 3 on it ends at the outline as any other that is wider than its Face |
| The Face has another loop | the wall that stands there. The end of a tube of radius 10 with a wall of 2 has a chamfer of 12: the wall of the bore ends it |

At a place of an Edge alone, that a contact point lies beyond a centre of curvature proves nothing: it is where a fold begins. That a place has no contact point at all proves of a chamfer that there is none, beside a fold as anywhere else ([What one place of the Edge proves](chamfer-lengths.md#what-one-place-of-the-edge-proves)). On the floor of a hole of radius 2.25 whose rim a wall cuts off to three quarters of a circle, the way across the floor comes back to the rim after 4.5 where the opposite side is still there, and a chamfer of 12 on the floor is refused with `Blend.TooBig`; one of 3 is a fold.

The ellipse shows both limits. On a rod whose section is an ellipse with the half axes 12 and 10 the least radius of curvature is 10² / 12 = 8.33, at the tips, and the largest 12² / 10 = 14.4, in the middle of the flat sides.

| Size on the top | Chamfer | Round |
|---|---|---|
| 7 | builds | builds |
| 9 | a fold: the band runs back at the tips and goes forward along the flat sides | a fold: the ball crosses the wall at the tips and fits along the flat sides |
| 11 | a fold | too big: a ball above the shorter half axis fits nowhere inside the ellipse, since it crosses the opposite side |
| 15 | too big: the band runs back everywhere | too big |

Both are asked of every place of the chain, not of some of them:

- **A ball fits nowhere.** The walk along the balls ([the proof](fillet-centres.md)) goes around the whole chain, as long as it finds no ball that fits. At a station the ball crosses a Face as deep as the radius exceeds the distance of the Face from its centre. That depth changes from place to place by no more than the centre moves, so two neighbouring stations tell for every place between them where both depths together exceed the way of the centre between them; else the walk goes closer. Where the ball lies well beyond a centre of curvature at both stations, it does so between them as well. Where the walk does not come around the chain, as for a ball many times larger than a rod, a smaller ball is asked instead: where that one fits nowhere, the larger one does not either.
- **A contact point goes forward nowhere.** Its motion is asked at the knots of the fit of the band and, between them, where it is greatest.

A chain of more than one Edge is never refused as too big for a chamfer that folds, also where all of them fold, as on a circle divided into two arcs: that is the weaker claim, not a false one.

## The cone of a chamfer

In the half plane through the axis of the arc the chord of a chamfer is a straight line. With one contact point on the near side of the axis and the other beyond it, on a plane across the axis or on a sphere, the line crosses the axis in one point, and turned about it gives a cone with its apex there. The near part of the chord is the band. The middle of the chord, from which the places across a chamfer are measured, may lie beyond the axis itself, so the cone is laid through the near contact point.

For a chamfer of a on the top by b down the wall, at a corner of radius ρ < a, the apex lies b · (1 − ρ / a) below the top, and the contact lines on the top cross a from both walls.

A cone beside the arc ends at the axis itself, so no contact point is found beyond its apex, and the chamfer is refused: with `Blend.TooBig` where the Edge bounds the cone alone, since every point of the cone then lies closer to it, otherwise with `Blend.UnresolvedSection`.

## How it is checked

The volume that a blend of the whole rim of a plate takes off is known from its slices: at the height z below the top the slice is the outline of the plate moved inwards by d(z), and an outline with corners of radius ρ moved by more than ρ has sharp corners. For a plate W by H with corners of radius ρ and a chamfer of a by b,

> V = ∫₀ᵇ [ W·H − (4 − π)·ρ² − (W − 2d)·(H − 2d) + (4 − π)·max(ρ − d, 0)² ] dz,  d = a · (1 − z / b).

It goes on without a step at a = ρ, and it does not know of apices or sharp Edges.

## Open

1. **Arcs that are no circles.** Along an ellipse or a spline the band folds as well, but not in one point: it meets itself in a sharp Edge that begins inside the band and runs over the joints.
2. **An arc at an end of the chain.** By the principle the blend before the arc goes on beyond the crossing with the band of the arc, into the Face that ends it. As at a fold inside the chain, nothing jumps at the size of the arc.
3. **An arc no larger than the resolution beyond the blend.** Where the apex and the crossing are closer than the shortest Edge, one Vertex could stand for both.
