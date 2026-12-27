# Crossing branches in a Boolean

The goal is to preserve each branch of the intersection of two Surfaces and give every incident Edge the same junction within local tolerance. A candidate in the zone where two Surfaces touch locates the crossing only approximately. Its local second order describes the directions of the branches. Their endpoint needs a separate check. For Surfaces that coincide over an area, see [Coincident Faces](coincident-faces.md).

## Searching two blend Surfaces

Both searches must find additional branches even when the caller supplies an intersection. The general search compares pairs of parameter rectangles. The section search measures the distance to the other tube along each cross section. For an oblique cut already known to the caller, locating the nearest ball on that tube repeatedly can dominate the cost of the Boolean.

| Evidence for the pair | Search |
|---|---|
| A reported tangency, including a point of contact | Use sections if the tube proof succeeds. The known touch zone excludes cells around the contact |
| A transverse branch with its own space Curve and no reported tangency | Use the general search over both patches |
| Only transverse branches carried by a Surface | Apply the same tube tests as for an unreported contact |
| No contact reported and equal-radius tubes share a ball | Use the general search to resolve the contact |
| No contact reported and no shared ball | Use sections if the tube proof succeeds |

Testing a known branch against pairs of cells samples the branch repeatedly. A Surface Curve needs a Surface evaluation for each of those samples. With only such branches the section search remains preferable whenever the tube proof succeeds and no shared ball calls for the general search.

An unsuccessful tube proof leaves the pair to the general search. Choosing the search scans the existing hints and allocates no new lists.

## Disjoint pieces of one Surface

The goal is to preserve intersections between turns of a folded Surface. Equality of two Surface definitions identifies points at equal parameters wherever both have data. It gives no proof that points at distinct parameters are distinct in space.

| Query | Decision |
|---|---|
| Two windows share parameters, allowing for whole periods | Use the shared region, rim or corner of the common map |
| Two bounded procedural windows have no shared parameters and their spatial boxes are separated beyond tolerance | The two pieces are disjoint |
| Two bounded procedural windows have no shared parameters and their spatial boxes can meet | Trace the intersection on the two windows |
| An Edge already has a PCurve on the same map, but the PCurve box misses the target window across every period | Retain the known section if spatial enclosures prove separation, otherwise search for piercings against the target window |
| The carrier covers the requested interval on both copies and the PCurve can meet the target window | Check the transferred PCurve against the space Curve |

A long Edge beside a narrow patch can overlap its spatial box while staying far outside the patch. Compare the Curve interval to the exact and oriented enclosures of the Surface, splitting the larger box first. Reject a pair only when an axis separates the enclosures by more than the tolerance. The subdivision budget limits this preliminary check. If even one pair remains undecided, the ordinary intersection search still runs.

The Surface search and the Edge search must agree. On the sheet `(u², v, u³ − u)`, the windows around u = −1 and u = 1 share the straight line `(1, v, 0)`. The rim of the first window at fixed v pierces the second one at that line. Losing this piercing leaves a traced Curve ending at the box of the second Face instead of its trim.

This costs a spatial box per bounded procedural window when the parameter windows are apart. A known carrier on a procedural Surface needs the box of its PCurve over the requested interval and one range comparison per parameter direction. The search for a disjoint window has the ordinary cost of tracing or projection.

## Locating the junction

The search clusters candidates within the crossing radius derived from relative curvature and pair tolerance. It uses the candidate with the most nearly parallel normals among those where the Surfaces meet. For an indefinite relative second form, the following rules apply in order.

| Evidence | Position and parameters |
|---|---|
| A supplied point of tangency in the zone | Use the supplied point |
| A known branch accounts for the crossing | Use its point |
| A spherical pole bounding a search range lies in the zone, lies on both patches within pair tolerance and has parallel normals within angular resolution | Use the pole as the common endpoint. Compute the branch directions and the reach of the zone at the regular candidate because the longitude derivative vanishes at the pole |
| Otherwise | Use the regular candidate |

The pole check examines the bounded sides of two parameter rectangles without allocation. Each qualifying pole needs projection onto both patches and a test of the two normals. An apex with a normal that depends on the approach direction cannot supply this evidence.

## Running into the junction

Two Surfaces that touch by construction do so only within the noise of their data. At the junction they miss each other by a gap g, often 10⁻⁹ mm, far below the linear resolution. What they cut out beside it is not two Curves that cross but a hyperbola around the half directions. With q = √|det Q|, the rate at which the Surfaces part across a half direction, the exact cut lies g / (q · s) off the crossing branch at the distance s from the junction, and its curvature differs by 2 · g / (q · s³). For g = 10⁻⁹ mm and q = 0.23 per mm the position is off by 10⁻⁶ mm at s = 4 · 10⁻³ mm, below anything that counts. The curvature is off by 0.14 per mm there, twice that of the whole branch in the example below, and it grows without a bound towards the junction. An Edge with such an end looks right and has the right length, but nothing can be offset from it.

So the last points of a branch say nothing about its direction and its curvature, although each lies on both Surfaces.

| Part of a branch that ends in a junction | Points |
|---|---|
| Beyond the zone of the junction, in which the Surfaces lie within the tolerance across the branch, and beyond the reach of the gap | Those of tracing. |
| From there into the junction | One piece from the last such point into the junction. |

In the junction the piece has the direction and the curvature the branch would have if the Surfaces touched. The direction is the half direction. Along the common normal the branch bends as both Surfaces do. Across it the third order decides: with the right curvature the third derivatives of a curve on either Surface agree along the normal, and the condition is linear in that curvature.

The reach of the gap is the distance at which the gap changes the curvature by a thousandth of κ, the largest curvature of the two Surfaces there: s³ = 2 · g / (0.001 · q · κ). It is at most as long as a step of the march at the curvature κ. A larger gap gives a longer reach but only by its cube root: 0.02 mm for 10⁻⁹ mm and 0.05 mm for 10⁻⁸ mm in the example.

The branch stays as it was traced in every other case:

| Case | Why |
|---|---|
| No point lies that far from the junction | Nothing is left to start from. |
| The piece would lie farther off a Surface than the traced points in its place, and farther than the gap | One piece does not follow the Surfaces there, as on a fitted Surface whose curvature changes over the reach. The branch may only become smoother, never less exact. |
| The branch stops short of the junction, or is closed and only divided there | It has no end to run in. |

A branch that goes straight through a junction is joined from its two halves in the same way.

The [cap of a round at a rounded corner](../kernel/parts/bugs/offset-the-end-of-a-round-at-a-rounded-corner.test.toml) needs it: the cap Edge ends where the round touches the cylinder of the corner, and a sketch offsets it by 1 mm. This costs the third derivatives of both Surfaces per end at a junction, and the comparison of the piece with both Surfaces. The traced points in its place are compared only where the piece lies farther off than the gap.

## Branches beside a crest

A stretch of contact may end just where its foot reaches the limit of the other Surface. The measured nodes of the crest supply the minimum, its slope across the parameter plane and the rim constraint at those parameters. When forming the PCurve, an exact match in the ordered nodes reuses those data. A second projection at the limit could round outside the search rectangle. A cut between nodes still requires a solve across the crest, even when it lies within parameter resolution of a node. Each lookup costs one binary search with no extra storage.

A transverse branch beside the crest of the gap can be much longer than the stretch that identifies it. The guide bends toward the prescribed end of the touch. A second seed near that end can miss the bent guide, even though its own trace follows the same branch. Check the first start against the new trace as well. A foot within the pair tolerance plus the Curve deviation must also match both Surface parameters up to spatial resolution. Otherwise retain the test for passage through the same side of the explained stretch. This costs up to one projection per previously traced start beside a crest and requires no new index.

## Rebuilding and imprinting

A trace from one side may stop at the crossing while a trace from the opposite side passes it. The two traces then share an arm. Count each arm once before assigning outgoing directions, both when splitting an exact passage and when rebuilding one inside the touch zone. A stopped branch retains its original seed and takes precedence over the same arm recovered by splitting a longer trace.

| Evidence for a half of a passing trace | Action |
|---|---|
| Both ends run into the crossing, or either trace lacks a transverse guide | Keep the piece |
| The far ends have different junctions, limits, uncertain regions, positions or places on either Surface | Keep the piece |
| The middle cannot be corrected to a regular seed at the same places, or that seed does not lie on the stopped branch on both Surfaces | Keep the piece |
| All tests agree | Omit the repeated arm |

Each comparison uses two endpoint evaluations after checking the end conditions. Matching ends require one correction and at most one projection. The comparison borrows the existing list of ends at the crossing.

A branch can leave the junction and return to it. When one end is rebuilt, the other may still need a new trace. A trace from a seed already covered by a different rebuilt branch duplicates it. The same branch at its other end stays eligible for rebuilding. The search stores one index per rebuilt branch and compares each candidate seed with at most that many Curves.

A trace can stop short inside a zone of tangency. The branch then identifies the junction it approaches. Before creating an Edge for imprinting, test the endpoint against the actual event. A distance beyond the sum of the local Curve and event tolerances gives a convergence error. This requires at most two additional Curve evaluations per open branch.

## An Edge both Faces share

Where a Face of one Body stands on an Edge of the other, or two Faces of one Body meet along their Edge, the Curve of the Edge is a known branch of their intersection. The rule:

**Pieces of the two Surfaces that lie against the shared Edge from opposite sides share the Edge and nothing else, however the Surfaces lie to each other along it.**

How they lie to each other is no evidence that something else is there. The ranges of the two Faces keep them apart beside the Edge.

| Along the shared Edge the Surfaces | What a search without the rule meets |
|---|---|
| cross at an angle | The normal cones of pieces at the Edge separate. The search ends there by itself |
| touch | No pair of cones separates. The distance follows the second order across the Edge, and a strip about it holds the pairs |
| cross, and touch at an end of the Edge | Towards that end the angle falls to nothing. No pair of cones separates there, and no strip holds, because the Surfaces cross |

In the last case the second order at the end can tell two crossing branches apart if the Surfaces curve there. The front of a wall that runs out without curvature leaves nothing to tell: the wall and the slanted wall above it, x = c · y³ and x = c · (y − k · z)³, touch at the origin to the third order. Without a rule such a pair ends as an undecided region and the Boolean as `IntersectionFailed(FaceFace, NotConverged)`.

The proof that two pieces lie on opposite sides uses the first derivatives over both pieces alone (`Search::beside_common_rim` in `surface_traced` of `pm-geometric-algorithms`). Both must lie against the rim line of their range that the Edge runs along, one within the part of the Edge that faces the other, and both must leave the Edge at a positive rate, each to its own side. It is asked from both Faces: where the Edge ends inside a rim of one Face, only the piece of the other lies within the Edge. The rule has no tolerance of its own. Points within the tolerance of each other then lie within a few tolerances of the Edge.

The rule covers an Edge that runs along a parameter line at the end of the range of both Faces, as the Edges of extrusions, lofts, sweeps and rounds do. An Edge that trims a Face obliquely to its parameter lines is searched, and so are two Faces that lie on the same side of their Edge.

The cost per known branch is its Curve and both Surfaces at 17 places, and per pair of pieces against both rims the bounds of the first derivatives of both pieces. Each pair the rule drops saves its subdivision.

### Both Faces on one side

A tool sunk into a block from their common Edge has its front on the same side of the Edge as the front of the block. The ranges no longer keep the Surfaces apart. Beside the tangent end they lie within the tolerance of each other over a zone: for the two walls above with c = 0.0012 mm⁻² and the tolerance of 10⁻⁵ mm it reaches about 0.2 mm / k down the wall. Inside it nothing can be told from the end itself.

**The zone of a tangent end is the first circle around it on which every place over both ranges is decided. What lies inside is the end, which is known.** A place is decided where the Surfaces are farther apart than the tolerance, or cross where no singular point can lie.

| At the end of a known branch the Surfaces | Rule |
|---|---|
| cross | None is needed |
| touch, and their distance follows the second order around it | The ball around a crossing of two branches |
| touch to a higher order, and a circle up to half the region is decided | The zone. Pairs inside are dropped, and a candidate inside is the end |
| touch, and no circle is decided | No zone. The Surfaces lie on each other or stay undecided |

A second branch that leaves the end crosses the circle, is found beyond it and is followed to the end. Where its trace stops inside the zone short of the end, the place stays an undecided region and the Boolean fails with `NotConverged`: how the branches join there is not known.

The circle starts at the minimum size of the search and doubles. It is asked in 32 directions, and between two of them where a range ends, where the distance changes its sign and where it turns round towards zero. This is evidence from samples, as for the ball around a crossing. It costs two feet and two normals per sample, only at an end of a known branch where the Surfaces touch and no ball holds.

Both rules are held by the unit tests of `surface_traced`, by `tangent_edge_tests` of `pm-operations` and by the part `bugs/a-loft-added-on-a-face-whose-front-runs-out-of-the-wall-without-curvature`.

## An Edge between two places on a Face

Where an Edge of one Body meets a Face of the other at a flat angle, it can stay within the tolerances of the Face from one event to the next. What parts the Face between the two events depends on the cuts of the Face with the two Faces at the Edge that join the same events.

| Cuts that join the two events | What parts the Face between them |
|---|---|
| None | The stretch of the Edge, as a section on the Face. Without it the cuts that end at either event would end inside the Face |
| At least one along the Edge, within the sum of their tolerances over its whole length | The stretch of the Edge. The cut is the Edge itself: kept beside it, it would leave a piece without a width of the Face at the Edge |
| Only cuts beside the Edge | These cuts. Between them and the Edge lies a piece with a width |

The events that the cuts themselves bring count too: a cut can cross the Edge at places no other question finds. The stretches between them are asked for after the cuts. A stretch that lies on the Face costs a pass over the cuts and the distance of two Curves per cut that joins its events.

## Ordering branches at a spherical pole

In the parameter rectangle every meridian has the same tangent. Around a pole they form a fan of rays. For the order of departing Lanes, measure distance from the pole along a meridian and use longitude as the polar angle. This chart has the metric of the tangent plane at its origin. Measure the departure of a PCurve from its ray in this chart with the Edge tolerance in length units. The usual comparison by turn, then curvature on a shared tangent, applies.

| Pole | Outward Face | Inward Face |
|---|---|---|
| North | Increasing longitude | Decreasing longitude |
| South | Decreasing longitude | Increasing longitude |

Each chord probe adds a sine and cosine pair and constant work, without allocation. Away from the poles the order in the parameter plane stays unchanged.

In the cut of a sphere by a cylinder that touches it internally at a pole and passes through its centre, each lobe of the intersection separates a cap of the sphere. The remaining wall pinches at the pole. Correct orientation puts the exterior on the same side of both lobes, so the final fan check detects that the subtraction would give a nonmanifold Body.
