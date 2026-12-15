# Offset surface

This document specifies how the kernel represents the surface at a distance from another: the goal, the principle, the tables of cases, the costs, the stages and what is open. The rules of the skin that uses it (Offset Surface, Thicken, Hollow) are in [surface-features.md](surface-features.md#offset-surface-and-thicken) and [hollow.md](hollow.md). How the code is documented is in [writing-docs.md](writing-docs.md).

## Goal

The offset of a surface S by the distance d is the surface O(u, v) = S(u, v) + d · n(u, v). For plane, cylinder, cone, sphere and torus, O is again a surface of the same kind. For every other surface (NURBS, extrusion, blend, sweep, loft, guided loft) O used to be a fit: a NURBS that meets S + d · n within `FIT_ACCURACY`. That is slow and bloats everything that comes after (see [Occasion](#occasion)).

No fit, no control points, no deviation.

## Principle

**The offset surface is its definition: base and distance. Everything the kernel demands of a surface follows from O = S + d · n by the same formula**: values and derivatives by differentiation, bounds over a region from the lengths of the derivatives of the base by the product rule, and what concerns the parameter plane (periods, spans, singular lines, ends) from the base, because O has the parameters of S.

Three consequences carry the design:

1. **O has the normal of S.** Where O is regular, O_u × O_v = (1 − d·κ₁)(1 − d·κ₂) · S_u × S_v with the principal curvatures κ₁, κ₂ of S (positive where S curves toward its normal). The normal, the cone of the normals over a region and the lines of curvature are those of the base; the principal curvatures of O are κᵢ / (1 − d·κᵢ).
2. **O needs one derivative more than it delivers.** n contains the first derivatives of S, so the k-th derivative of O contains the (k + 1)-th of S. The contract of every surface is derivatives up to order 3 (`MAX_DERIVATIVE_ORDER`); so the base must deliver the fourth derivatives at a point. That is the same situation as for the sweep, whose frame contains the tangent of the spine and which takes `Curve::fourth_derivative` for that.
3. **O ends where d reaches a center of curvature.** At 1 − d·κᵢ = 0 the points of O run together, beyond that O is turned inside out. As for every type that can fold (blend, sweep, loft), regularity over the region used is a precondition that the producer establishes, not a property of the type.

### Which surface gets which offset

One rule, one place (`GeometricAlgorithmsSurface::offset` in `pm-geometric-algorithms`):

| Surface | Offset | a point at (u, v) lies at | Deviation |
|---|---|---|---|
| any, distance 0 | the surface itself | (u, v) | 0 |
| Plane | the plane, moved along its normal | (u, v) | 0 |
| Cylinder, Sphere | the same kind about the same axis or the same center, radius r + σ·d | (u, v) | 0 |
| Torus | the same with the minor radius r + σ·d | (u, v) | 0 |
| Cone | the cone of the same axis and the same half angle α, radius R + σ·d / cos α | (u, v − σ·d·tan α) | 0 |
| offset surface over B with distance e | the offset of B by e + d (according to this table; for e + d = 0 thus B itself) | (u, v) | 0 |
| any other that has fourth derivatives | the offset surface over it | (u, v) | 0 |
| round: a blend surface with a circle of a radius r between two surfaces, that runs out at neither end | the round of radius r ± d between the offsets of its supports, along the same edge, started at the cross section at t0 with the contact points of the base | (u, v) | measured against the points of the base, offset along the radius of its exact cross section; within the linear resolution, otherwise the offset fails (`NotConverged`) |
| any other | fit of S + d·n over the region (`NurbsSurface::fit`) | (u, v) | the measured one of the fit |

The fit is the general case that every surface has; all rows above it are exact and optimizations of it, tested against it. Which row applies follows from the kind of the surface alone: behind no row stands a second one. A round whose new round cannot be built (a support has no offset, there is not a cross section everywhere between the offsets) or does not lie on the offset points has no offset; the fit does not step in.

**The normal of a round.** The data of a blend surface are a fit of its envelope within `FIT_ACCURACY`. The fit binds the points, not the derivatives: its normal deviates from the radius of the cross section by the slope of the error (measured on bug report 2026-11-26-193930: up to 6.6·10⁻⁷ rad), and over a distance of many radii this moves a point by more than two fits deviate from each other (there 22 mm · 6.6·10⁻⁷ = 1.45·10⁻⁵ mm). The normal of the round is therefore that of its envelope, the radius of the exact cross section (`section_at`): along it the points of the base are offset, against which the new round is measured. After the rebuild, the last row only hits surfaces whose definition rests on a curve on an offset surface (see [Fourth derivatives](#fourth-derivatives)).

An offset surface over an analytic surface or over an offset surface never exists: the table folds both. That is an invariant of the type.

A drafted Surface ([draft.md](draft.md)) is a Plane, a Cone or the sweep of a ruling along a curve; its offset is that of its kind by the table, the offset surface over the sweep where it is no Plane or Cone, with the same contract. A Face that a local operation carries onto it and offsets as well (Hollow after Draft) needs nothing of its own ([local-face-operations.md](local-face-operations.md)).

### The contract of the surface, method by method

O over the base S with distance d (`SurfaceEval` and the methods of `Surface`):

| Method | Offset surface | from where |
|---|---|---|
| `eval`, `normal` | S + d·n; n | base |
| `derivatives` up to 3 | by differentiating S + d·N/\|N\| with N = S_u × S_v | base up to 3 and `fourth_derivatives` |
| `fourth_derivatives` | none (would need the fifth of the base) | – |
| `periods`, `spans`, `span_widths`, `singularities`, `parameters_are_lengths`, `defined_region`, `held_at_ends` | those of the base | base |
| `poles` | none: at a pole of the base O ends (see `domain`) | – |
| `domain` | that of the base, ended at a pole of the base with `DomainLimit::Pole` | base |
| `normal_cone` | that of the base | base |
| `bounding_box`, `extent_along` | those of the base, extended per direction by d times the range of this coordinate over the cone of the normals | base |
| `derivative_bounds`, `higher_derivative_bounds` (third; fourth ∞) | from lengths that no choice of axes loosens: N = S_u × S_v and g = \|N\| with the product rule, n from N = g·n; the first and second derivatives of g, n and O from the middle of the region via the bounds of the next order, where that is smaller; over the quarters where \|N\| is not fixed within a factor of 2 | `higher_derivative_bounds` of the base; empty where it has none |
| `derivative_enclosures`, `exact_piece` | none | – |
| `approximate` | the Taylor patch of the sum S + d·n: the Taylor polynomial of the base to the degree its own bounds allow (3 where its fourth bounds are finite, 2 where only its third are) plus d times that of n to the degree its bounds allow (2 from its third bounds, 1 from its second); the remainders add, that of n times \|d\| (`summed_taylor`) | `higher_derivative_bounds` of the base, the bounds of n from the lengths (row above) |
| `has_taylor_patches`, `has_principal_parameter_lines` | like the base | base |
| `parameter_line` | the curve of the line on O (`Curve::Surface`) | like the sweep away from its closed forms |
| `similar` | the offset surface over the image of the base, distance times length factor, under a reflection with reversed sign (the normal stays S_u × S_v of the image) | base |
| `is_analytic`, `implicit`, `uv_of` | no | – |
| `is_procedural`, `can_fold` | yes | consequence 3 |

The enclosures converge with the region: the box of O is that of S plus d times the box of the cone, and the cone becomes narrow with the region. A box that grows by \|d\| across the board would never bring the subdivision of the intersection below 2·\|d\|.

### Regularity

The producer (`offset` with surface, distance and region) gives the offset surface only where it is regular over the whole region:

| Check | Error |
|---|---|
| the base is defined and regular over the region, without a pole | `SurfaceEnds` with the reason of the base |
| at the middle of the region both factors 1 − d·κᵢ are positive, and what remains of the radius of curvature is a surface at the linear resolution: longer than the smallest size of a feature, 10 resolutions, by more than one resolution (`Principal::radius_clears`, since 2026-11-26; before one resolution) | `Focal` |
| over the whole region (1 − d·κ₁)(1 − d·κ₂) > 0, proven from the same bounds: \|S_u × S_v\| and (O_u × O_v)·n are positive in the middle and stay so up to the boundary, because their slopes times the reach take away less (the slope of the second does not contain n_u, because n_u is perpendicular to n: at most \|O_uu\|·\|O_v\| + \|O_u\|·\|O_uv\| in u). Where that is not enough, the region is halved in the direction that takes away more from the first unproven of the two statements | `Focal`, where twelve halvings are not enough or a point with a factor ≤ 0 is found |

From the second and the third it follows that both factors are positive everywhere in the region: they are continuous, their product vanishes nowhere, so neither changes its sign. This replaces the sample of the fit (the principal radii at the places where the fit takes a point) by a proof over the region. The fit keeps its sample.

### Fourth derivatives

`SurfaceEval::fourth_derivatives(u, v)` gives the five partial derivatives of fourth order at a point, or nothing where the type does not have them in closed form. It is the counterpart of `Curve::fourth_derivative` and has exactly one consumer: the third derivative of an offset surface.

| Type | fourth derivatives | from where |
|---|---|---|
| Extrusion | ∂u⁴ S = P⁗(u), the others 0 | `Curve::fourth_derivative` of the profile |
| Sweep | R⁽ʲ⁾ q⁽ⁱ⁾ + δᵢ₀ P⁽ʲ⁾ with the angular velocity ω of the frame up to ω‴ | fourth derivative of the profile, fifth of the spine |
| NURBS | from the Bézier piece that holds (u, v); rational with the quotient rule | like `Nurbs::fourth_derivative_at` |
| Loft | the weights in v and the sections in u each up to fourth order | fourth derivative of the section curves |
| Guided Loft | the loft and the motion onto the guides on jets of order 4 | fourth derivative of the guides |
| Blend | the data of the band up to fourth order | the pieces of the fit |
| Plane, Cylinder, Cone, Sphere, Torus | closed forms | only for curves on them (below) |
| Offset | none | would need the fifth |

A surface that rests on a curve has fourth derivatives only where the curve has a fourth derivative. A curve on a surface (`Curve::Surface`) has them where its surface has fourth derivatives and its curve in the parameter plane has a fourth derivative; on an offset surface therefore never. That is why for the tower "offset of a surface that rests on a curve on an offset surface" the fit remains: the general case of the table above. The tower only arises if an edge of a wall (an offset face) serves as profile, spine, section or guide of a new surface and this is offset again.

For a guided Loft, compute the derivatives of the section weights and guide runs once per evaluation. Both are piecewise polynomials of degree at most three, so their fourth derivatives vanish within each span. The guide itself can have a nonzero fourth derivative. Compose its Curve with the parameter map of the chain piece, then compose the result with the run. The same motion that moves the Loft acts on each row of partial derivatives, with the pure u derivatives taken from the section at a node. At a chain joint all orders use the same piece.

The exact offset requires higher derivatives on every section and every piece of each guide that defines the Surface. If a piece lacks them, the whole Surface uses the fit. This makes the choice independent of the evaluation point. Testing availability scans the sections and guide pieces without allocating. The evaluation uses at most five entries per jet and one additional row and column of partials compared with order three.

### Approximation

**The approximation of a sum is the sum of the approximations of its summands, each to the degree its own bounds allow, and its deviation the sum of their deviations.** The intersection subdivides the offset surface by its Taylor patches (`Surface::approximate`). A Taylor polynomial of O itself of degree k − 1 needs bounds of the k-th derivatives of O, which hold those of the order k + 1 of the base: of degree 2 it takes the fourth bounds of the base, and it has none where they are ∞. O = S + d·n is a sum: the base S has bounds one order above those of n, and its Taylor polynomial goes one degree higher.

| Region | base S | normal n | deviation | Taylor polynomial of O itself |
|---|---|---|---|---|
| no third derivative of the base jumps | degree 3, remainder of the fourth order | degree 2, remainder of the third order | R₄(S) + \|d\|·R₃(n) | degree 2, R₃(S) + \|d\|·R₃(n) |
| the third derivatives of the base jump (a joint of the order 3: the knots of the sections of a loft, of a NURBS) | degree 2, of the third order | degree 1, of the second order | R₃(S) + \|d\|·R₂(n) | none |
| the second derivatives of the base jump | none | none | – | none |

The second row is what the subdivision of a loft against its offset needs: the joints of the sections of a loft are dense in u (the union of the knots of all sections), and without a patch across them the tree of the offset splits along every joint into slivers. The bounds of n are those the lengths give over the region (the row `derivative_bounds` above), the second derivatives of the approximation those of O over the region.

### Kinks

Where the base is only C1 (at the line where a loft passes into its straight ray, at the joint of two sections of a loft), its curvature jumps and with it the first derivatives of the offset: O is only G1 there, a kink in the parameters, none in space (`singularities` reports the line as a joint of order 1). Surface and normal are continuous, the velocity S_u and with it every quantity from first derivatives jumps.

Whether a line is a kink follows from the order the base reports for it. The loft reports per section the joints with their exact order: those of the curve (`Curve::joints`, line, circle and ellipse none), the ends of a cubic map with C2 (its extension joins with C2 there) and the ends of a straight ray with C1. So at the end of a naturally extended loft there is no kink of its offset. Before, it reported every boundary of the spans as a C1 joint across the board; at places without a jump, intersections (directions of a crossing per side) then computed with noise instead of a quantity (library 00475432, Boolean NotConverged).

**Principle.** *What runs smoothly across a kink in space runs kinked in the parameters: every algorithm that presupposes first derivatives there splits at the line and computes on each side with its own derivatives. The lines of a region are delivered by one place (`Surface::joints_in`, including those at the boundary of the region), the sides of a line by a second (`Singularity::sides`).*

| Where | what happens at a kink |
|---|---|
| geodesic and path (`Surface::path`) | no step runs across the line: one ends at it, all its stages evaluated on its side; the next starts beyond it with the rate of the same direction in space. A path that starts on the line starts on the side into which it runs |
| fit of a curve in parameter space (`Surface::fit_pcurve`) | a break where the curve crosses the line, and one each `FIT_ACCURACY` before and after it |
| offset of a curve on the surface (`Offsets`) | tangent, velocity and curvature from the curve in space where it is known (`offsets_along`, the lane of an edge) |
| area and mass (sides of the triangulation) | a gap between chord and curve is integrated in cells between the lines, the sum of the cells at once; the strips break where the chord or the curve crosses a line. This holds for the joints of every order, not only the kinks: across the joint of the second order at a knot of the base the derivative of the density jumps ([quadrature.md](quadrature.md#principle)) |
| crossing of two branches on a line (intersection) | the directions per pair of sides, and two nodes of the curve before and after it (see [hollow.md](hollow.md#edges-with-a-tangent-end)) |

Occasion: bug report 2026-11-25-181832. Without the rule, the geodesics that move the walls for the extend ran on across the kink with the rate of the other side, and their ends were noisy by 10⁻⁴; the fit of the moved edge did not reach its accuracy (`NotConverged`), after that the measurement of the area.

## Costs

For a realistic World: a body with 20 faces on procedural surfaces, each 100 mm long.

| | fit (before) | offset surface |
|---|---|---|
| creation | 10⁵ evaluations of the base per surface (second derivatives) and the normal equations of the fit, seconds | a regularity proof per span, with finer subdivision as a principal radius approaches the offset distance |
| memory | 10³ to 10⁵ control points per surface (24 bytes per point) | the base Surface, distance and shared caches for regional bounds, enclosures and approximations |
| evaluation | one NURBS evaluation | one evaluation of the base one order higher and O(1) arithmetic |
| enclosures per region | one pass over all Bézier pieces in the region (with hundreds of spans per direction, milliseconds) | the bounds of the base and about 800 operations (microseconds) |
| intersection curves | a node at every knot line of both fits: over 1000 points per edge | as many pieces as the curve itself needs |
| deviation | up to `FIT_ACCURACY` per surface, goes into the tolerance of the edges | 0 |

For a [guided Loft](loft-guides.md), the cost of proving regularity depends on both the shape and the inset. As the distance approaches a local radius of curvature, a factor 1 − d·κᵢ approaches zero. The term d·n also magnifies the variation of the normal. Both effects reduce the size of the regions over which the derivative bounds prove that the wall stays regular.

The Loft keeps the factors of its derivative bounds separately for each parameter axis. Regions with the same u interval reuse the section derivatives relative to the anchors. Regions with the same v interval reuse the magnitudes of the weights and their signed ranges on each polynomial piece. Combining them uses the same outward rounding as evaluating the whole region directly. Per section, the stored terms cost 272 bytes per distinct u interval and 40 bytes plus 80 per polynomial piece per distinct v interval, excluding allocation and map overhead. They live with the Surface.

## Stages

1. **The type.** `OffsetSurface` in `pm-geometry`, the variant `Surface::Offset`, every place of the kernel that distinguishes by the kinds of surfaces. The arithmetic for n and its derivatives in two variables exists once, over numbers and over ranges (like the jets in one variable). `fourth_derivatives` for sweep and extrusion.
2. **The rule.** `offset` gives the offset surface according to the table; the skin takes it unchanged (displacement 0, deviation 0). The analytic forms and the offset surface are tested against the fit. The part tests with offset free-form surfaces are approved anew after volume and area have been checked against the old values within the deviation of the fit.
3. **Fourth derivatives of the remaining types:** NURBS, loft, guided loft, blend; after that the analytic types and `Curve::Surface`. Every type that gets them thereby moves from the last row of the table to the second-to-last.
4. **STEP.** The offset surface is written as `OFFSET_SURFACE` over its base where the base is written exactly (NURBS, extrusion), and read; otherwise like every procedural type as a fit.

## Open

1. **The offset surface against its base.** Locally a surface never intersects its offset. The intersection does not know this and proves it by subdivision until the boxes separate. The relation belongs on the surface (`Surface::constructed_contacts` of the SSI plan, section 8.7), as soon as it is built there.
2. **Fourth bound and enclosures of the offset surface.** They would need those of the base up to fifth order. The approximation does not need them since it takes the base and n each to its own degree (see [Approximation](#approximation)); the proof of a curve piece on an offset surface has only the bounds of the lengths.
3. **Blend surface as the base of an offset surface.** Tried on 11-26: the blend surface has the fourth derivatives from the quintic pieces of its fit; with them it would carry an offset surface. But the Boolean B − O of the hollow of library 00463446 then no longer converged; across the knots of the fit the fourth derivative has no bound, the subdivision splits there. Not adopted; the round with one radius has had its closed form since then (table above), for the other blend surfaces the fit remains. The NURBS surface has carried an offset surface since 11-26: its fourth derivatives come from the Bézier piece that holds the point (`Patch::fourth_derivatives_at`), its bounds hold per pair of knot intervals, and across a knot the offset has a joint one order below that of the surface. In the library one part that previously failed at the fit now fails at the Boolean (00474220, `IntersectionFailed.NotConverged`): the same deficiency as with the blend, the intersection does not carry across every joint of the offset.
4. **Offset of a blend surface with variable radius, a chamfer or a support that is a curve.** Built is the round with one radius between two surfaces (table above, `offset_round`): its balls keep their centers, the radius changes by the distance, and the supports are offset by just as much. It touches the offsets of its supports as exactly as the base touches its supports; against the offset points of the base it lies off by what the fits of both rounds deviate (library 00463446: at most 3.2·10⁻⁶ mm, median 4·10⁻¹⁰). For the other blend surfaces the fit remains: with variable radius the circle does not lie in the great circle of the ball, and the offset is the envelope of the balls of radius r(u) ± d, whose circle shifts. The round that runs out at one end (`BlendStart::RunOuts`) is fitted too: its new round would have to start with full radius within its range, but the edge does not lie on the offset supports, and the blend surface has no such start (reports 201929 and 204152; the hollow of 201929 needs 0.26 s). Such a fit costs seconds for large faces (report 193930: 7 s for 334 spans); the start "cross section in the interior" is the next step when a part needs it.

## Occasion

Bug reports 2026-11-24-204146 and -204319: a regular hexagon (circumradius 4.79 mm), swept with 71° twist along a spline through three points (length about 95 mm), hollow 1.5 mm inward, both end faces open. Measured on main (release, native, one thread): hollow 14 to 20 s; in the browser 33 s.

| Where the time goes | Share |
|---|---|
| fit of the six offsets (`fitted_offset`), of which a good half evaluations of the sweep | about 25% |
| Bézier pieces and bounds of the fitted NURBS in intersection and Boolean (`interval_patch`, `higher_derivative_bounds`, `KnotVector::basis`, copies) | about 60% |
| arc length of the spine per evaluation of the sweep (1.5 million intervals of the quadrature) | 17% (contained in both) |

Counters of the hollow: 774,175 evaluations of surfaces, 1,936,339 of curves, 85 intersections of two surfaces (together 8.4 s: NURBS × NURBS up to 860 ms per call, sweep × NURBS about 150 ms, plane × NURBS about 150 ms), 198 intersections of curve and surface. The edges between the walls carry over 1000 points, because the intersection curve gets a node at every knot line of both fits. A C2 fit of third degree to 10⁻⁶ mm needs hundreds of spans over 95 mm of twisted surface; everything after that scales with them.

## Status

Signed off on 2026-11-25. Built are stages 1 and 2 and, of stage 3, the loft and the NURBS surface without pole (11-26: hollow of library 00592132 8.6 → 1.4 s; 00270055 and 00038267, whose fit did not reach the accuracy, build correctly; of the 445 parts with `shell(`, 272 instead of 270 correct). The times are in [hollow.md](hollow.md#measurement-part-204146).

Guided Lofts now supply fourth derivatives where the sections and guide pieces support them. The [Shell regression](../kernel/parts/bugs/shell-on-a-spline-guided-loft.test.toml) checks the topology and mass properties against the fitted result. Its budget permits the eight Curve fits of the Loft. Shell adds no fits.

## Decisions

- **A type of its own instead of a better fit.** A fit of higher degree or with fewer knots would remain a second representation of the same surface with a deviation that goes into every edge. The offset surface is exact and its costs do not depend on an accuracy.
- **Contract up to the third derivative for the offset surface too.** A fillet on a wall of a hollow needs the third derivatives of its support (`SupportPoint::bent`); a type that delivers only two would need a case distinction at every such consumer.
- **The fit stays the general case.** It is the reference against which every exact row is tested, and carries the tower over curves on offset surfaces.
- **No fit behind the round** (2026-11-26, bug report 193930 "Shell 1 is too slow"). Until then the new round was measured against S + d·n with the normal of the fit and replaced by the fit at more than the linear resolution. At a wall thickness of 22 mm the round of radius 28 between a plane and a torus thus lay 1.45·10⁻⁵ mm "off", although its exact cross sections are those of the base (centers to 2·10⁻⁹, directions to 4·10⁻¹¹): what was measured was the noise of the normals, and the hollow fitted for 7 s. Now the offset is taken along the radius of the exact cross section (deviation there 9.9·10⁻⁷ mm, the two fits; over all part tests 7.9·10⁻⁷ to 9.9·10⁻⁷), and a round that does not pass the check fails. Hollow of the report 7.17 s → 0.06 s; the 197 parts with `shell(` among 5,000 of the library deliver the same results.
- **The approximation as the sum of those of the base and of n** (2026-12-15, signed off on the user's instruction to decide alone). The Hollow of the lofted grips of the compatibility corpus (`shell-lofted-grip`, `js-handle-cover`, four more that go on to later features) proves that a loft and its offset 2.2 mm inward do not meet, by subdivision. It ended at the limit of 65,536 pairs of nodes: 358,939 pairs were needed. Two causes, both looseness of enclosures, not a missing relation: the bounds of the higher derivatives of the loft summed the magnitudes of all sections (10 to 200 times what the derivatives are, since what the sections share does not cancel), and the offset had no patch across the dense joints of the sections. With the loft bounds by ranges summed about one section within each piece of the weights (`LoftSurface::relative_derivative_bounds`) the pairs fell to 82,223, with the approximation as the sum to 31,243; the Hollow of the grip takes 5 s, its volume equals that of the earlier kernel to 10⁻⁶. The approximation of O itself as the better of its own Taylor patch and the sum was measured too and gave the same counts: the sum is at least as tight wherever both exist. The relation of a surface and its offset (open point 1) would end the search without subdivision; it is not needed for convergence now and stays open.
- **The round is rebuilt, not scaled and not carried as an offset surface over the fit** (2026-11-26). The offset surface over the blend surface was tried (open point 3) and failed at the knots of the fit. The round between the offset supports is an ordinary blend surface with its own definition: everything the kernel knows about blend surfaces (cross sections, contact curves, the path "Sections" of the intersection) holds for it unchanged, because it really touches its supports. Measured: hollow of library 00463446 18.1 s → 0.75 s (two fits of 3 s each and the intersections with the fitted surfaces drop out), thicken of report 173931 4.0 → 1.5 s; the 445 parts of the library with `shell(` together 389 → 305 s with the same results.
