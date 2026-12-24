# The ruled side: built, not searched

The side face of a thickened sheet at a boundary edge, and the step face of a skin at a smooth edge between faces that move by different distances ([hollow.md](hollow.md)), lie on the ruled surface between two images of an edge: the lines that join the points of equal share of the ranges of both images. Both are bounded by the two images and, at each end of the edge, by the line between the ends of the images there.

## Goal

The side costs what its construction costs: the surface and the curves of its four boundary edges in its parameter plane come from the construction, without a projection, a fit or a search. Before, a thicken of a G2 fill of four edges took 0.55 s, of which 0.32 s went to 24 fits of curves in parameter planes, half of them onto a candidate that was then rejected (bug report 2026-11-28-231216).

## Principle

**The side is the ruled loft between the two images.** The loft of two sections with affine maps and the weights of degree 1 (`LoftSurface`) is the ruled surface exactly: S(u, v) = (1 − v) · I₀(φ₀(u)) + v · I₁(φ₁(u)), φₖ the affine map from the share u ∈ [0, 1] onto the range of image k, counted in the direction of the edge. On it, by the construction:

| Boundary curve | Curve in the parameter plane | Distance from the surface |
|---|---|---|
| image k (k = 0, 1), parameter t over its range [a, b], a at the share 0 | the line u = (t − a) / (b − a), v = k | 0: the section itself |
| the line at the end of share s ∈ {0, 1}, from image i to image 1 − i, over [0, L] | the line u = s, v from i to 1 − i in proportion to τ / L | the larger distance of its two ends from the ends of the ruling at s: the difference of two segments is affine along them |

A line at an end that lies farther than the tolerance from the ruling there does not close the side: a clean failure (`SidesDoNotClose`, `Steps`), as before.

Where the images end at different shares of the edge, the loft leans against the lines along which the points of the edge go from the one image to the other, and on a curved side it lies beside them. The kernel measures by how much and builds no side that leans too far (`SideLeans`); the bound and its reason are in [hollow.md](hollow.md#vertices-that-split).

**Special cases are analytic surfaces that are the loft within the tolerance.** Where the loft lies in a plane or on a cylinder or a cone, the side takes that surface, for the closed forms of intersections and projections downstream. A candidate is proposed from the edge (as before) and taken where the images and the lines at the ends lie on it and the loft meets it at 5 × 5 places across and along, within the tolerance: the test of the special case against the general one, at run time. On an analytic surface every one of these checks is a closed form or a fit of a curve onto a surface with an inverse in closed form.

| Edge | Side |
|---|---|
| its rulings lie in one plane (a line on a flat face, a circle or a ruling of a cylinder) | the plane, where it is the loft |
| a circle whose normal turns about its axis | the cylinder or the cone about that axis, where it is the loft |
| every other edge, and where no special case holds | the loft |

The extrusion of the edge along its normal is no longer a candidate: where the normal is the same along the edge, the loft is that extrusion, and the check of the extrusion needed the general projection onto an extrusion of a general curve, the most expensive of all.

The facing of the side is read at the middle of the loft, (u, v) = (½, ½); on a special case at the projection of that point, in closed form.

**Beyond the ends of the Edge the side runs straight on.** The two images are given over their ranges only. Continued each by its own Curve they leave the rulings at different rates, and the Surface between them creases beside the Face: on the side of a thickened loft (bug report 2026-11-20-175426) the image on the loft Face is a circle, which turns on, and the image on the offset is a Curve on the offset of a Surface that runs straight on beside its Face, which changes its speed where the curvature of that Surface ends. The loft of both had a crease of 1.5° along the line that closes the side. A round of the rim rolls on the side, and its contact curve leaves the side beside the end of the Edge: its blend Surface found no cross section beyond the crease, and the round failed (`TooBig`). The ruled loft therefore runs straight on in u beyond the shares 0 and 1 (`LoftSurface::straight_beyond`): each image along its tangent at the end, at its speed there, so that the Surface is C1 across the closing lines whatever the Curves of the images do beyond their ranges. A ring has no ends. Cost: the point and the tangent of each image at its two ends, once.

## The loft over any curve

The sections of a loft were limited to lines, circles, ellipses and polynomial NURBS curves, because the loft gave its fourth derivatives in closed form from those of its curves. The images of an edge are curves on offset surfaces, on blends, or rational NURBS from an import. The loft now takes every curve; it has fourth derivatives exactly where every curve of a section has them (`Curve::has_higher_derivatives`), as the sweep surface does with its profile. Everything else the loft computes from its curves (points, derivatives to the third order, boxes, bounds, domains, spans) every curve has.

## What the loft needs of its curves

The validity check proves that a face does not fold from the normal cones of its cells, which for a loft come from boxes of the points and derivatives of its sections, and for a sweep (and its offset) from the curvature and tangents of its spine. Exact sides over curves on offsets of fills, blends and sweeps showed where those enclosures did not shrink with the region; each was a weakness of the kernel, not of the side:

- **A tangent box for a curve on a surface.** A `SurfaceCurve` had no tangent cone, so its box of C′ held the origin at every size. It now follows from the mean value theorem: C′(t) lies within B₂ · (t₁ − t₀) / 2 of C′ at the middle, B₂ the bound of |C″|.
- **The bound of |C″| across a jump of the second derivatives.** The second derivatives of a surface were bounded by their value at the middle of the region plus the third bound times the half widths, which needs them continuous. Across a knot line of the base of an offset, or the C2 end of the extension of a NURBS, the third bound is ∞, and so was |C″|; the curve of an edge on the side of a face crosses such a line within the accuracy of its fit. They are now bounded span by span of the surface; C‴ and C⁗ stay ∞ across.
- **Derive before cutting.** The tangent cone, the box of C′ and the curvature range of a NURBS curve differentiated a piece cut to its part of the range, which divides the rounding of the cut by the width of the part once per order: over a sliver beside a knot (a range that reaches a rounding beyond the end of the spine of a sweep) the curvature came out as −8 on an arc of curvature 0.03, and the offset of the sweep lost its normal cone along every knot line, at every size of cell (400,000 cells, 17 to 24 s per face in the deep check before). They now derive the whole piece and cut the derived coefficients (`Segment::derivative_boxes_over`, `Segment::derivative_cone_over`), as the bounds of the higher derivatives already did.
- **A range of slivers.** A range that takes in a knot by a rounding to either side consisted of slivers only, which were all left out: it visited no piece. They are now visited where nothing else holds their points.
- **The box of a loft.** It summed the ranges of the weights apart, as if they did not sum to 1: between two upright segments half their length beyond each end. Split into positive and negative parts, the weights give the union of the boxes of the pieces widened by M times its width, M the negative part over the region: the union itself between the nodes of two sections, widened by a rounding where a face reaches a rounding beyond a node.

## Intersecting a narrow strip at a section end

The region of a ruled side can reach just beyond the end of one of its section Curves. Splitting at that end leaves a narrow strip. Its patch can have a small positional error and a persistent angular error because the derivative across the strip is measured over a short interval.

The general Surface intersection compares conservative normal cones. When the patch cones separate and the enclosing cones still overlap, split the piece with larger angular uncertainty. For a piece with a patch use the error bound on its normals. For a piece without a patch use the full half angle of its normal cone. Its patch error is zero by convention even when it spans nearly all possible normal directions. Refining only the strip in that case spends the pair budget along its length. Equal priorities retain the first piece, and a piece below the minimum size yields to the other. The separation test and subdivision budget stay unchanged.

## Cost

Per side: the loft (two sections moved in, no allocation beyond the blend), four lines, two distances at the ends. The special cases as before, but for the extrusion. No fit of a surface and no fit of a curve for the general case.

## Measured

Release, one test at a time. Bug report 2026-11-28-231216, Thicken 1: 67.5 s before the curve of a cross section closed on its blend, 0.55 s with the candidates, 0.05 to 0.1 s with the loft. Whole part tests (features and the checks of the runner), main against now: report 223028 (twisted hexagon) 20.6 s to 0.7 s, 173931 18.3 s to 3.8 s, 225706 10.7 s to 8.1 s. A round on a side of a thickened ball (225706, Fillet 3) evaluates the exact side more often than its fit: 1.8 times the curve evaluations, 142 ms instead of 106 ms in the blend. Boxes of lofts are tighter everywhere: 45 part tests changed only in them. The union of two lofts between three planes takes 56 ms instead of 50 ms, the extent of a loft along a direction now also taking its box.
