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

## A supplied point where the Surfaces touch

Two blends along neighbouring Edges touch one support, and their cut ends in the corner where their contact Curves cross. The caller knows this point better than the search can find it. Beside it the Surfaces part so slowly that what is read from them there means little.

| Question at the corner | What the Surfaces tell there | Rule |
|---|---|---|
| Where does a branch beside the crest of the gap turn round? | A circular round leaves the support with the square of the distance, a curvature-continuous one with its third power. Their cut is one arm of a cusp, which leaves the corner along the contact Curve of the circular round. The least gap across the crest stays below the accuracy of the root search over some thousandths of a millimetre. | The branch turns round in the supplied point that lies on the crest within the tolerance and inside the zone of the turn. The zero of the root search holds only where there is no such point. |
| Where does a branch end if the crest lies on a rim of the range? | It does not turn round there. It leaves the range where the rim crosses the other Surface, and the question of that Edge names the same place. A supplied point on the rim can lie within the tolerance beside it: two walls of radius 12 mm copied 0.007 mm beside each other have a corner 0.004 mm from their crossing, where they are 2·10⁻⁶ mm apart. | The zero of the root search holds. No supplied point moves it, and none on a rim moves a turn inside the range. |
| Where do the two arms that meet in a turn start? | The crest looks for the branches beside it in the middle of the stretch below the band. It finds none there where the cut lies beyond the ranges or is wider than the part the crest explains. One arm can be a few hundredths of a millimetre long, since a round is searched a little beyond its contact Curve. | Where the Surfaces touch in the turn, at the border of its zone, on each side of the crest: no guide passes such a turn, so each arm needs a start of its own. An arm that leaves the ranges before that border starts where a rim of a range crosses the other Surface inside the zone. The supplied point in the turn alone gives both arms. |
| On which side of the crest does an arm run? | The arms of both sides end in the same point of the crest. | A point on the crest within the tolerance lies on neither side. Counted for one of them, the end of a long arm would make it a duplicate of a short one that was traced first on the other side. |
| Which branches end in that turn? | A guide stops where the Surfaces come too near to touching for a step, about 10⁻⁴ mm before the corner. The start beside the crest does not say which branch belongs to the turn: where the stretch below the band has a start on one side of the crest only, the arm of the other side is traced from its other end. | Where the Surfaces touch in the turn, every branch whose guide stops in the explained part over its zone, whatever start it was traced from: the certificate of the crest leaves room for no other one there. A guide that runs round the turn passes it, also within the tolerance of a supplied point. An end beyond the zone or beyond the explained part stays where it is. |
| Which branches end in the corner where the band of the crest is not proven? | The proof needs the gap convex across over a ribbon that reaches sixteen zones to each side of the crest, and a joint of a fitted band in it can spoil that. The second order does not help. Along the crest its eigenvalue in the corner is rounding, and beside the corner it has the sign of the side on which the guide stopped. The cuts of one corner with rounds whose widths differ by 0.05 mm came out as a crossing in the corner, as a junction beside it and as undecided. | Only where the search would leave the end undecided, the least gap is measured along the crest. A supplied point on the crest where the Surfaces touch is the turn if the gap leaves the tolerance downward on one side of it and upward on the other. Of several such points it is the one with the most nearly parallel normals. Every branch whose guide stops between these two borders ends in the point. An arm that passes the lower border within the ranges and has no branch yet starts there. A point on a rim of either range is no turn. |
| What stopped a guide beside a turn in which the Surfaces cross? | A guide passes such a turn. One that stopped there ran into something else, such as the end of the data of a Surface, and its last regular place can lie a whole step before it. | The end stays unexplained, and the search says so. Led into the turn, the branch would leave the Surfaces by the bend of that step, up to 10⁻³ mm. |
| Which direction and which curvature has a branch in the point at which it is split? | Beyond the corner of two curvature-continuous rounds both run on in the plane of the support. The cross product of their normals is the error of their fits and nothing else. | Only outside a zone of touch the split takes a node from the two Surfaces. Inside it both halves keep the data the branch was traced with. |

The zone of touch is the one of the search: with θ the angle between the normals and x the direction of the branch, sin²θ ≤ tol · |Q · x|, or sin θ times the diagonal of the region at most 2 · tol. A node taken there turns the branch by an arbitrary angle, and the piece beside it leaves the cut by up to a millimetre.

Two cases are not covered. Where one arm has its start in the middle of the stretch or stops beside an unproven turn, and the other one leaves the ranges inside the zone of the turn, that short arm is missing in the answer. It is shorter than the zone, and lies in the strip by which a range reaches beyond the contact Curve. And where rounding gives the two eigenvalues in the corner opposite signs, the search takes the corner for a crossing of two branches and never asks for the turn. The half directions of that crossing nearly coincide, and one of two arms that both run on within the ranges can be missing.

The first rule costs the place of each supplied point against the crest per turn, with an evaluation, a projection and a point of the crest for one inside the zone. The question for a rim costs one more point of the crest per turn. The starts at the border of a zone cost the normals in the turn and one search across the crest per turn without another start, and the question for the side one evaluation of the branch and one of the Surface per sample that lies beside a traced stretch. The rule for the stopped ends costs the place of each stopped end against the crest per turn; for one inside the zone the second order of both Surfaces in the turn, and one more trace of the branch where they touch there. The rule for an unproven band costs, per end the search would leave undecided, the place of each supplied point where the Surfaces touch against the crests, and two root searches along the crest. In a turn it adds two searches across the crest, one more trace per branch that ends there and the trace of an arm without one. The rule for the split costs the second derivatives of both Surfaces per point.

## The last piece into a fixed end

A guide that stops in the zone of a turn or of a junction ends in the point the search knows there. That end has no direction of its own, since the normals are parallel in it. It takes the tangent and the curvature of the node before it. The last piece has these at both of its ends, and in the zone nothing corrects it.

The nearer a node lies to the end, the less its tangent and its curvature say. In the corner of two rounds on one plane, the older one curvature-continuous and 2 mm wide, the newer one conic and 2.5 mm wide, the cut leaves the contact Curve of the newer round as y = 1.1 · x^1.5 beside it. One guide had its last node 4.5·10⁻⁵ mm before the corner. The cut lies 3.3·10⁻⁷ mm beside the contact Curve there, and the normals of the two rounds are 4.5·10⁻⁸ rad apart. A rounding of 1.4·10⁻¹⁴ mm in the height moves the node by 3·10⁻⁷ mm. Its tangent was off by 0.09 rad and its curvature two thousand times too large, 2.4·10⁵ per mm. The guide left the cut sideways by 1.7·10⁻⁴ mm on its last 3·10⁻⁴ mm and crossed the contact Curve beside the corner, so the check of the Body rightly refused it. Rounds 0.01 mm narrower or wider were built: their guides happened to stop 1.4·10⁻⁴ mm before the corner. The error of a fitted band does the same farther out, 2·10⁻¹⁰ mm of it at 2·10⁻³ mm.

The last piece is a step of the guide, and its curvature turns a step by at most the bound of the march, 0.11 rad. Beyond that bound the guide asks where it ends best:

| Last node of the guide inside the zone | What the guide does |
|---|---|
| The end does not lie ahead of it, or lies 0.11 rad or more off its tangent | The node gives way, and the question is asked of the one before it |
| Its curvature, over the way to the end, turns it by at most 0.11 rad | It stays |
| Its curvature turns it further, and from no earlier node in the zone does the guide run into the end with less swing altogether | It stays, for the branch itself bends that far |
| Its curvature turns it further, and from an earlier node the guide runs into the end with less swing altogether | The nodes after that one give way |

The swing of a piece is what the angles between the legs of its control polygon add up to beyond the angle between its tangents at both ends, times its length. A piece that bends one way does not swing, by whatever angle it turns. The last piece has the same tangent at both ends, so all of its turning is swing: 10 · θ · s for a node s before the end and θ off the way there, and κ · s² for its curvature. The swing of a guide is the sum over the pieces between the nodes that stay and the last one. For the guide above it falls from 7·10⁻² to 3·10⁻⁵ rad · mm from node to node, and jumps to 2·10⁻³ with the last one. The first node of the chunk and the nodes outside the zone never give way.

A branch can turn far within the zone. Under the top of a block runs a post whose top line lies in the top, and a curvature-continuous round of 0.5 mm along the edge of the top passes it: the cut of the round and the post comes into the point where both touch the top as an arm of a cusp, 4.7 · d^1.5 beside the top line at the distance d. The range ends on that line, so the end is the zero of the root search, 2.2·10⁻³ mm beyond the point, and the branch is divided in the point afterwards. The arm turns by 0.9 rad over the 16 pieces in the zone, and the curvature of the last node, next to the point, turns the way into the end by another 1 rad. The guide keeps its nodes up to that one or the one before it, and passes the point within 10⁻⁵ mm.

Four other rules fail. The sum of the turns, without taking off what the branch itself turns and without the lengths, is least for a guide that runs into the end straight from the border of the zone: in the example it gave up 16 of the 17 nodes, and the guide ran 1.9·10⁻³ mm beside the point in which the branch is divided. If a node gives way as long as its curvature turns the piece too far, the first node just below the bound decides: one with 0.109 rad is still disturbed and swings the guide by 2·10⁻⁵ mm. A branch that really bends that far would lose all its nodes in the zone. A bound in length on the curvature times the square of the step drops the regular nodes of long steps. Comparing the swings of every guide, without asking the curvature first, takes nodes from regular guides as well: at more than half of the ends in the part tests instead of one in 140. At half of those the last piece comes closer to the way into the end by less than 10⁻⁶ mm.

One thing is not covered. Where the last step of a regular guide is long, the last piece lies on the far side of the cut, since it runs into the end with the direction of its node: up to 1.3·10⁻⁴ mm beside the cut, 3·10⁻³ mm before the end. It does not cross the crest, and it keeps to both Surfaces far within the tolerance.

The rule costs one product per fixed end, and for an end whose last node turns too far the control polygons of two pieces per node in the zone, without an allocation.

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
| touch, no ball holds, and neither eigenvalue of the second order is flat across the region | No zone. The end is a crossing or a touch as any other: the search finds the branches beside it, and the second order joins them there |
| touch to a higher order (an eigenvalue is flat across the region), and a circle up to half the region is decided | The zone. Pairs inside are dropped, and a candidate inside is the end |
| touch, and no circle is decided | No zone. The Surfaces lie on each other or stay undecided |

A second branch that leaves the end crosses the circle, is found beyond it and is followed to the end. Where its trace stops inside the zone short of the end, the place stays an undecided region and the Boolean fails with `NotConverged`: how the branches join there is not known.

The third row is the foot of a round boss that touches the side of its block: its Fillet runs out to a point where the round touches the side, with a curvature difference of 1/r across the Edge and one of the order of 1/R along it. The bands beside that point are too narrow for a ball, but the second order says that two branches cross there. Whether a circle is decided is no substitute for this question: only places over both ranges are asked, and where the direction in which the surfaces part last lies beyond a range, a circle is decided about an ordinary crossing as well.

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

**A stretch that lies on an Edge of the other Body is a section on that Edge.** An Edge that touches another one meets it in a point, as an Edge that touches a Face does. Where a second event lies within that touch, the way between the two events runs on the other Edge. It runs along the boundary of the Faces there, not inside them, so the rule for Faces does not find it. An example is a tower on a wall with a quarter round of radius 10 mm, whose outline is 1.001 times as large as that of the wall. The arc of the wall starts 0.01 mm before that of the tower and stays within the tolerance of the wall Edge of the tower for 0.014 mm (√(2 · r · tol)). Without the section over these 0.01 mm the outline of the Face both share stays open. The stretch lies on the other Edge where each of the two Curves stays within the sum of their tolerances of the other over its whole length.

What the sizes give, measured with outlines scaled between 0.991 and 1.009 about a point of the wall:

| Outline | The union |
|---|---|
| The wall runs on into the front, at a cylinder | builds at every size. As a feature it fails with `Check.EdgeTooShort` at 0.99999 and 1.00001: the step between the two arcs leaves an Edge of 0.0001 mm |
| The wall runs on into a front without curvature at its start | builds where the tower stands upright. Leaning, it fails with `IntersectionFailed` from 0.999 to 0.9999, and in some cases at 0.99999 and 1.00001: the two fronts lie on each other within the tolerance over a stretch without a known end |
| The front and the wall end in a cusp | fails with `Unresolved` or `NotManifold`, for a leaning tower at 1.00001 and 1.0001 also with `IntersectionFailed`: from 0.994 to 1.006 at a front without curvature, from 0.995 to 1.005 where it runs straight at both ends, and from 0.9995 to 1.0005 at a cylinder. The tips are thinner than the tolerance, and beside each other nothing tells which is the outer one |

### Open points

Both fail with a named error and leave the Bodies as they were.

- **A leaning tower at a smooth corner whose front starts without curvature:** `IntersectionFailed(FaceFace, NotConverged)` from 0.999 to 0.9999 times the size of the wall, and in some cases at 0.99999 and 1.00001. What is missing is a rule for where the stretch ends over which the two fronts lie on each other within the tolerance.
- **Outlines that end in a cusp:** `Unresolved`, `NotManifold` or `IntersectionFailed`, from 0.994 to 1.006 at a front without curvature, from 0.995 to 1.005 where it runs straight at both ends, and from 0.9995 to 1.0005 at a cylinder. What is missing is a rule for which of two tips thinner than the tolerance is the outer one.

## Ordering branches at a spherical pole

In the parameter rectangle every meridian has the same tangent. Around a pole they form a fan of rays. For the order of departing Lanes, measure distance from the pole along a meridian and use longitude as the polar angle. This chart has the metric of the tangent plane at its origin. Measure the departure of a PCurve from its ray in this chart with the Edge tolerance in length units. The usual comparison by turn, then curvature on a shared tangent, applies.

| Pole | Outward Face | Inward Face |
|---|---|---|
| North | Increasing longitude | Decreasing longitude |
| South | Decreasing longitude | Increasing longitude |

Each chord probe adds a sine and cosine pair and constant work, without allocation. Away from the poles the order in the parameter plane stays unchanged.

In the cut of a sphere by a cylinder that touches it internally at a pole and passes through its centre, each lobe of the intersection separates a cap of the sphere. The remaining wall pinches at the pole. Correct orientation puts the exterior on the same side of both lobes, so the final fan check detects that the subtraction would give a nonmanifold Body.

## An Edge that runs on past a pole

No PCurve passes a pole. In the parameter rectangle a great circle through a pole of a sphere is two meridians half a turn apart, and the line of the first one goes on beyond the rectangle: its points lie on the circle, but the region it bounds is not that of the Face. So a distance in space does not tell that such a PCurve is wrong. The PCurve has to lie in the domain of the Surface ([`Surface::holds_pcurve`](../kernel/crates/geometry/src/surface.rs)), and the run of Edges has a Vertex at the pole.

An operation that lets an Edge run on beyond its Vertex, such as a round whose strip takes the Face at the end of a shell and lets the other end grow up to the band, decides by where the pole lies:

| The pole lies | Curve of the Lane beyond the Vertex | Vertex at the pole |
|---|---|---|
| on no part of the grown Edge | the PCurve of the Lane goes on; a fitted one is fitted again | none; the grown part merges with the Edge |
| at the Vertex the Edge grows from | a new PCurve from the pole: the other meridian for a great circle, else a fit | that Vertex stays, the grown part is an Edge of its own |
| inside the grown part | one PCurve per side of the pole | a new one splits the grown part; the piece up to it merges with the Edge |
| at the far end | the PCurve of the Lane goes on up to the pole | the Vertex at the far end |
| at an apex of a cone or a spindle torus that the Curve runs through | none: the Curve leaves the Surface there | the growth is refused |

[`continued_pcurve`](../kernel/crates/geometric-algorithms/src/create.rs) gives the PCurve and refuses a range with a pole inside, `poles_passed` beside it finds the places to split at, and merging two Edges at a Vertex on a pole is refused in both places that merge ([after a merge of Faces](../kernel/crates/operations/src/merge.rs) and [after a blend](../kernel/crates/operations/src/blend/stitch.rs)). The cost is one test of the domain per continued Lane, and one projection per pole of the Surface.

**Open:** a flat end Face of a round whose rim on a sphere runs through a pole. The cut of its plane with the sphere ends at the pole, no one branch joins the Vertex to the contact point, and the round is refused with `IntersectionFailed`.
