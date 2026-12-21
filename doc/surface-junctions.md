# Crossing branches in a Boolean

The goal is to preserve each branch of the intersection of two Surfaces and give every incident Edge the same junction within local tolerance. A candidate in the zone where two Surfaces touch locates the crossing only approximately. Its local second order describes the directions of the branches. Their endpoint needs a separate check. For Surfaces that coincide over an area, see [Coincident Faces](coincident-faces.md).

## Locating the junction

The search clusters candidates within the crossing radius derived from relative curvature and pair tolerance. It uses the candidate with the most nearly parallel normals among those where the Surfaces meet. For an indefinite relative second form, the following rules apply in order.

| Evidence | Position and parameters |
|---|---|
| A supplied point of tangency in the zone | Use the supplied point |
| A known branch accounts for the crossing | Use its point |
| A spherical pole bounding a search range lies in the zone, lies on both patches within pair tolerance and has parallel normals within angular resolution | Use the pole as the common endpoint. Compute the branch directions and the reach of the zone at the regular candidate because the longitude derivative vanishes at the pole |
| Otherwise | Use the regular candidate |

The pole check examines the bounded sides of two parameter rectangles without allocation. Each qualifying pole needs projection onto both patches and a test of the two normals. An apex with a normal that depends on the approach direction cannot supply this evidence.

## Rebuilding and imprinting

A branch can leave the junction and return to it. When one end is rebuilt, the other may still need a new trace. A trace from a seed already covered by a different rebuilt branch duplicates it. The same branch at its other end stays eligible for rebuilding. The search stores one index per rebuilt branch and compares each candidate seed with at most that many Curves.

A trace can stop short inside a zone of tangency. The branch then identifies the junction it approaches. Before creating an Edge for imprinting, test the endpoint against the actual event. A distance beyond the sum of the local Curve and event tolerances gives a convergence error. This requires at most two additional Curve evaluations per open branch.
