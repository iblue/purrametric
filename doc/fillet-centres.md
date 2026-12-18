# The coordinate of a rolling ball

## Goal and principle

Build the same connected band regardless of its division into Edges, the position of a periodic seam or the direction of traversal. A constant radius fixes the two support offsets. Their connected intersection carries the sections. The selected run supplies the side, the initial branch, limits and any imposed controls. Losing the projection of the centre onto the Edge does not end a contact.

## Centre travel and controls

**Approved on 2026-12-17.**

A station is a centre, the parameters of both support contacts, the oriented tangent of the centre path and the derivatives of both contacts by distance along it. Regularity requires an oriented tangent of the common offsets, forward movement of the centre and the prescribed order of the contacts. March in the tangent direction using the existing predictor and corrector. Fit the guiding Curve through the stations in travel order. Scale the increasing parameter to the run's domain so the rest of the operation has finite bounds. The Curve determines the planes of the section solves. Both support constraints, the profile and their derivatives are evaluated anew in those planes.

| Evidence for the next stretch | Consequence of following the connected solution |
|---|---|
| An existing guide is regular and carries the same ordered sections | Keep it. The analytic forms and an ordered Edge coordinate are equivalent parameterizations, to be tested against independent continuation. |
| A constant ball has regular contacts and centre motion but its projection onto the Edge stalls, reverses or is not unique | Continue in the oriented tangent of the centre path. No later evaluation, trim, derivative, inversion or extension may require a monotone foot on the Edge. |
| A subdivision or seam of a support passes under a contact | Continue at the same section with the lifted parameters and orientation. Split the result there without restarting the branch search. |
| A different support or an end limits the solution | Carry both contacts to the first actual event and use the boundary walk. A genuine terminal section and a regular limit at a run-out bound the march. |
| A closed run returns to its original section | Close only with matching position, tangent, both contacts, orientation and winding. Crossing the plane of the start elsewhere does not close it. Use periodic data for the fit and its derivatives. |
| A control specifies an Edge place | Keep the [existing value and interpolation on the selected run](fillet-variable.md). A varying course requires one order-preserving correspondence through its controls. An ambiguous correspondence is unsupported until an explicit law is specified. Never reinterpret Edge fractions as centre fractions. |
| The section or occupied strip is proved to fold, cross its support, collapse or violate a size bound | Return the physical limit at the first violating station, except at a prescribed regular limit. A parameter singularity alone supplies no such proof. |
| No unique continuation, no error bound, exhausted search or loss of numerical resolution | Report the first unresolved interval and the responsible participants. Preserve the active side, last regular section and original error across all retries. |

The distinction between ordered and independent coordinates concerns evaluating the same connected set. Matching endpoints alone is insufficient. Verify the differential of the ordered parameterization along its usable intervals and the actual contacts at either end. A failed fit alone grants no permission to change the section, the policy at a wall or a variable law. Keep numerical failures distinct from capability, tolerance and geometric size failures. Reuse the current guide, continuation, framing and fitting implementations. A change of guide does not authorise a second section solver.

## Verification and cost

Begin with constant circular sections. For the oblique cylinder use both sides of r = R(1 − sin α), including R = 20 mm, α = 60°, r = 3 mm. At each section recover φ from the radial coordinates of the centre. Compare its position and both contacts with the analytic ellipse, then invert its section, check the sign of the motion, both sides of the seam, Face tangencies and the retained material. Repeat with the seam moved, the selection reversed and a split at the high tip. Exercise a regular correspondence and the independent march on the same input. Preserve the five-piece F43 run, the eight-piece ring, the tangent run-out and the existing variable controls.

For N accepted steps, B rejected steps and M fitting stations there are O(N + B) small constrained solves and O(M) evaluations besides adaptive subdivision. The periodic cubic fit and its storage are linear in N. Bound the total attempts and report the last usable interval on exhaustion. An exact analytic representation needs neither the sampled guide nor its station table. Compare section counts, solver counts, time and memory separately for ordinary and nearly singular inputs.

## Building the guide from the selected run

The [builder](../kernel/crates/geometric-algorithms/src/blend_build/guide.rs) checks that the foot of the centre is a local distance minimum in the Edge coordinate. On a regular solution, loss of a minimum at the high tip of the ellipse marks the loss of forward travel. If the ordinary construction fails, a constant ball between two Surface supports can use the independently marched centres. The guide changes the planes of the section solves. It leaves the profile and contact equations intact. An independent march must pass the same [fold check](../kernel/crates/geometry/src/blend_surface.rs) across the entire section at each fitted knot. The centre of a 3 mm ball on the inside of a 2 mm circular rim can traverse a circle of radius 1 mm beyond the axis. Orienting this circle along the Edge makes its contact on the mantle travel backwards. Reversing the guide would reverse the other contact. The fold check excludes that path for both the half turn and the complete turn. This check costs one section evaluation per knot on an independently guided roll. A failed second construction retains the earlier rejection. A varying course keeps its prescribed correspondence.

For an open run, solve for both terminal sections and clamp the interpolating cubic to the terminal tangents. For a closed run, march to the initial section, correct on its normal plane and require agreement of the centre, tangents and both contacts. Parameterize by cumulative chord length on the original interval. The periodic fit must reproduce the lifted contact parameters of the march. The winding comes from the high end of the solved interval even when the march ran backwards. For inversion on a closed band start from the nearest section of the entire guide to include both sides of the seam.

The [tests](../kernel/crates/geometric-algorithms/src/blend_build/guide_tests.rs) also exercise the independent construction where the Edge coordinate works. Moving the seam and reversing the exact ellipse preserve the sections. Splitting the original ellipse retains its terminal tangent planes. Fitting the Edge halves independently changes those planes enough to move one terminal section by 0.000029 mm. For that control the exact guide isolates the band fit from the endpoint error.

### Independent volume check

For the cylinder of radius R = 20 mm, H = 200 mm, let a = R − r, n = (sin α, 0, cos α), d = (cos φ, sin φ, 0) and C the centre given below. Let D run along the unit great circle from d to n through angle θ and v = |C′| with primes denoting derivatives by φ. The divergence theorem gives three times the volume as

    2π R² (H − r / cos α) + π a² H + ∫∫ r (v − r C″ · D / v) (C · D + r) dθ dφ.

The first two terms are the remaining cylinder wall and the plane. The base has zero flux. The last term integrates the band over 0 ≤ φ ≤ 2π and 0 ≤ θ ≤ acos(d · n). This uses only the input dimensions.

At 30°, 45°, 59°, 60°, 61°, 65°, 68°, 70° and 75° use r = 2 mm, R(1 − sin α) and 3 mm. Seven of the 27 built before independent continuation. All 27 now build. The largest absolute difference from numerical quadrature is 0.000247 mm³. At 60° the three reference volumes are 250936.99212089, 250630.38775029 and 250455.88153176 mm³. The [solid sweep](../kernel/crates/testing/tests/sweeps.rs) checks all three and the four remaining Faces. Shifts of a terminal section induced by a change of support still need separate tracing.

## Measurements

The offset marcher alone reaches both halves of the oblique ellipse at the three requested radii. With the cylinder axis along z and the cutting plane through (0, 0, H) with normal (sin α, 0, cos α), the centre has radial component (R − r)(cos φ, sin φ, 0) and height H − ((R − r) cos φ sin α + r) / cos α. The contact offsets from that centre are the radial unit vector and the plane normal, each scaled by r. Neither formula requires an Edge foot.

At the high tip the signed centre speed per radian of the Edge is R − r / (1 − sin α). At R = 20 mm and α = 60° the three measurements are +5.07180, 0 and −2.39230 mm per radian for r = 2, 2.67949… and 3 mm. The independent marches from φ = 0 and π/4 each reach the opposite meridian in both directions. Each step advances along the preceding oriented tangent. The test checks the centre, both contacts and their unit-travel derivatives at every accepted node against the ellipse. The position errors and the velocity errors scaled by R − r are within linear resolution.

This establishes continuation from an exact section. The following test isolates the rest of the fit from the selection of that section.

### The ball and the section frame

The [independent march](../kernel/crates/geometric-algorithms/src/blend_build/guide.rs) uses the radius that determines both support offsets. A [conic](conic-fillet.md#principle) and a circular section with the same radius share this march. A constant width gives no such radius. The separate tests for a spherical corner and the tube equations continue to require a circular arc.

At the terminal station reconstruct both centres from the unrolled support parameters, the signed radius and the two normals. Each must agree with the marched centre, and each lift must agree with its own limit. The origin of the conic frame is the chord midpoint and generally differs from the rolling centre. The terminal check costs one evaluation of both offsets with constant storage.

The [comparison](../kernel/crates/geometric-algorithms/src/blend_build/conic_tests.rs) uses the ellipse for R = 20 mm, α = 60° and r = 3 mm. At 65 stations both profiles reproduce the analytic centre, both contacts and their fitted images. The material test then distinguishes the sections delivered between those contacts.

### Delivering two open halves on the analytic guide

Supply the centre ellipse above directly to the [existing spine construction](../kernel/crates/geometric-algorithms/src/blend_build/guide_tests.rs). Fit the original rim independently as two open half ellipses, in the angular coordinate of the Edge. Seed each half first from one end, then from the other. The signed speed of the Edge projection has no role in the plane of a section. In particular with a seam at π/4 the high tip lies inside a fit. The seam at zero places it at the split.

All 24 combinations of radius, seam, half and start deliver both springs. At 33 stations on each fit the centre and both contacts agree with the exact positions to linear resolution. The test checks the solved section and the fitted Surface separately. The sine of each contact angle times the ball radius meets the same bound. At five equally spaced angles including the two springs, the distance from the fitted point to the analytic centre differs from the radius by at most the fitting accuracy. Inverting each of these 3960 points on its own half recovers a station within linear resolution along the ellipse, measured by chord distance.

The knot test finds no backward motion. The [tube check](../kernel/crates/geometry/src/blend_surface/tube.rs) covers each complete half against its own centres. The signed clearance bound covers the entire circle at every parameter of both halves against both supports to linear resolution.
At the split and at the seam compare the fitted Surfaces at their respective end parameters. Use the same [tangent-plane check](fillet-curvature.md#tangency-across-the-shared-section) as for two G2 pieces. This covers the full transverse circle at the join and uses the longitudinal span on each side to determine the lever. The [combined normal bounds](fillet-curvature.md#contacts-between-stations) take 512 differential intervals at each join, for every radius, seam and starting end. With the direct difference alone the same comparisons took 5905 to 8192 intervals per join.

These are checks on fitted Surfaces before trimming. Selecting the branch from an Edge alone, fitting its periodic guide and carrying that coordinate through the delivered Body remain open.

### Eight open pieces in one ring

The last Fillet of `fillet-ring-over-rounds` is one closed chain of eight Edges. Enabling independent travel for a periodic Edge alone leaves the original failure at 4.4524584 on Edge 125. Allowing an open interval to use its two terminal sections recovers the ring. At 1 mm it leaves 13279.67132412 mm³ and 4023.12701305 mm². The earlier values were 13279.67131610 mm³ and 4023.12701158 mm². All eight choices of the first Edge give the same volume at 1 mm. At 0.5, 0.9, 1, 1.1 and 1.5 mm, the 30 Faces and the respective volumes agree between the explicit order, its reversal and propagation from one pick.

The control where a tangent continuation folds and must stay outside the chain yields the same Body. The last Fillet uses 486 section evaluations instead of 1389, 5694 Newton solves instead of 7500 and no matrix rounds instead of 144. The median time over 24 alternating pairs with one worker was 31.2 ms, previously 34.1 ms. Only changed counters of that Fillet were updated.

### Pivot between two straight runs

The five-piece run in F43 alternates three straight sections with two mirror-image turns over rounds of radius 8 mm. The first refusal on the upper turn occurs in the plane normal to the selected Edge at its start. The radius continuation reaches 3.98 mm there before Newton fails at 7.96 mm. The geometrical limit of **that plane** can be computed without solving the section.

Use the original coordinates and the upper turn. Let L = 40 − 16/√3 in mm, a = 8 − r and h = L − r/√3. The axis of the older round points along (1, √3, −1)/√5 and meets the offset of the flat support at (−h, r, h). The centre runs through

    C(θ) = (−h, r, h) + a (−√(5/6) cos θ + sin θ / √2, 0, √(5/6) cos θ + sin θ / √2).

The meeting normals of the straight walls give sin θ = ±√(3/8) with cos θ positive. The normal plane at the start of the selected Edge requires z = 40 − 4√3. Even on the whole ellipse, z is at most h + 2a/√3 = 40 − √3 r. The last solution is at r = 4 mm, at the opposite end of the turn. At r = 7.96 mm the entire ellipse misses that plane by at least 6.858921 mm. Decreasing the step of the radius continuation cannot reach the requested section there.

The first true transition has centre (−26.212876, 7.96, 26.178235) in mm. Its two contacts are (−26.212876, 0, 26.178235) and (−33.106438, 11.94, 26.178235). The latter follows by adding r times the common outward normal (−√3/2, 1/2, 0). The transition has moved √3 r/2 = 6.893562 mm along the straight Edge from the old split. Interchanging x with −z gives the opposite transition and reflecting in z gives the lower turn.

In an isolated measurement, rotate the cylinder to the axis of the [inclined cylinder fixture](../kernel/crates/geometry/src/test_support/blend_fixtures.rs), reversing the axis as necessary. Use sin α = √(2/5), cylinder parameters π ± asin √(3/8) and the centre ellipse as the guide. Fit the selected Edge separately. March between the two transitions from each end using the plane through the destination centre with the tangent of the straight run as normal. At each radius and in both directions the offset marcher reached the destination plane in 16 steps. The first column of errors includes both contacts and the centre at all accepted stations. The second measures the delivered Surface against the two exact contacts at 33 equally spaced parameters. The third measures chord distance between the recovered and original centre after inverting nine points of the delivered Surface from spring to spring at each parameter. Errors in mm are rounded up.

| Radius in mm | March | Fitted springs | Inversion | Intervals per join |
|---:|---:|---:|---:|---:|
| 3.98 | 5.54 × 10⁻¹⁰ | 4.19 × 10⁻⁷ | 7.28 × 10⁻⁹ | 512 |
| 4 | 4.46 × 10⁻¹⁰ | 4.19 × 10⁻⁷ | 7.24 × 10⁻⁹ | 512 |
| 4.02 | 3.49 × 10⁻¹⁰ | 4.20 × 10⁻⁷ | 7.21 × 10⁻⁹ | 512 |
| 7.96 | 1.31 × 10⁻⁸ | 2.47 × 10⁻⁷ | 8.97 × 10⁻⁹ | 615 |

For each turn join a straight band on the two tangent planes at each end. Use 8 mm of straight travel and the incident fit span on the turn to set the [contact lever](fillet-curvature.md#tangency-across-the-shared-section). Check the position and tangent planes on the full shared section from spring to spring. With the direct normal difference alone the first three rows each took the full budget of 4096 intervals on each of the two angular spans. The last row needed 30158 intervals apiece in a diagnostic run allowing the proof to finish. The table gives the counts with the combined bounds. The budget and acceptance criteria are unchanged.

The [regression test](../kernel/crates/geometric-algorithms/src/blend_build/guide_tests.rs) now compares the analytic guide in both directions and the independent march between the two prescribed sections at all four radii and at 7.99 mm. It inverts five positions at each of 33 stations on each fit, giving 2475 inversions. Each join must pass the tangent-plane check over the entire section.

### Carrying the four shifted contacts

The [tracer](../kernel/crates/operations/src/blend/trace/terminal.rs) keeps the ordered guide where it can carry the whole run. Replacing it whenever a pair of neighbouring contacts could bound a band removed existing splits and lost 14 matches, including references in subsequent Sketch and Hollow features. Where a numerical rejection prevents a constant circular chain from reaching its limits, the tracer collects the transitions on the neighbouring bands before trimming any of them. The contact must leave its Face in the direction of the joint, reach the next Face across a smooth Edge and carry both contacts onto the two new supports. An ambiguous transition cannot prescribe the next section. Opposite traversals exchange the contacts. Both limits are required to replace the coordinate. The trims on each neighbour must retain a positive interval. Each chain can change coordinate once. The original rejection survives an unsuccessful continuation.

The [march](../kernel/crates/geometric-algorithms/src/blend_build/guide.rs) starts with the smaller of the lengths for the target turn at the ball curvature and at the larger of the two angular speeds of the contact normals. Both speeds follow from the support derivatives and the solved rates per unit of centre travel. At 7.99 mm the cylinder offset has radius 0.01 mm. Using only the ball radius could exhaust the step reductions at the first station.

On that turn positional refinement alone left a tangent error on the planar spring. In the first fitted interval the normal difference reached 0.00007451 at a lever of 0.044737 mm, exceeding its share of the tolerance. The [fit](../kernel/crates/geometric-algorithms/src/blend_build/chunks.rs) now includes the distance of each exact radius vector from the fitted normal line in the residual of regular independent rolls. The same [contact check](fillet-curvature.md#contacts-between-stations) verifies position and tangent planes on both springs over **every** fitted interval. The test uses the first-order budget for a circular Fillet.

| Radius in mm | Fitted intervals | Checks on cylinder | Checks on plane |
|---:|---:|---:|---:|
| 3.98 | 56 | 306 | 288 |
| 4 | 56 | 305 | 291 |
| 4.02 | 56 | 320 | 306 |
| 7.96 | 74 | 319 | 703 |
| 7.99 | 90 | 335 | 1229 |

The [pivot sweep](../kernel/crates/testing/tests/sweeps.rs) checks the change at 4 mm, the contraction of the centre path at 8 mm and rejection at 8.01 mm. At 7.96 mm the four centres agree with the two analytic turns within the linear resolution. The [assembled solid](../kernel/parts/fillet/pivot-with-two-turns-between-shifted-straight-runs.test.toml) has twelve Faces. Its volume of 137133.81422148 mm³ agrees with the earlier solid at 137133.81422273 mm³. Its area differs by less than 0.00000006 mm².

### Orientation at shifted contacts

The [independent guide](../kernel/crates/geometric-algorithms/src/blend_build/guide.rs) now uses the order of the contacts at both prescribed limits. With the direction T of increasing travel and the radial direction e, the contact from left to right turns towards e × T. Thus T points along right × left for the two radial unit vectors. Use the signed support normals for the two vectors. A pair parallel within the angular resolution at the ball radius gives no resolved orientation. The same offset derivatives supply the signed tangent and the rates for the march.

On a regular independent roll, the [section frame](../kernel/crates/geometric-algorithms/src/blend_build/section.rs) also follows the contacts. Project the vector from the centre to the middle of the chord into the plane of the section and normalize it. The vector is the bisector of the minor arc. Differentiate it with the same linear combination of velocities before projecting and normalizing. This removes the rotation induced by pairing the contact with an unrelated point of the Edge. The Edge still fixes the angular origin on ordered runs and at tangent run-outs.

At a joint the affine map from the first angular coordinate to the second has slope +1 or −1 according to traversal. Its intercept is the signed rotation from the second radial axis at zero to the first, around the oriented axis of the second section. The [tracer](../kernel/crates/operations/src/blend/trace/rim.rs) applies this map to the shared PCurve and to a fold apex. Profile scales on noncircular sections are unchanged. Computing only the slope failed both the closed eight-piece ring and the round of a Subdivision crease with a run-out at each end. Both build with the full map.

The [cylinder test](../kernel/crates/geometric-algorithms/src/blend_build/guide_tests.rs) carries each of six successive 30° arcs on the same nominal 180° Edge. At one end the nominal and actual tangent can differ by 150°. Orienting the march alone still left normal errors times the radius up to 1.65 × 10⁻⁵ mm at the sampled stations. All six now meet the 10⁻⁵ mm allowance in position and angle times radius, and recover the same section at 990 points by inversion. The pocket exhibits an actual reversal at a change of support. Each terminal reuses one offset evaluation. Each joint needs at most two section frames and one angle. The change adds no persistent storage.
