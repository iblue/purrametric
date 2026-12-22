# Adaptive quadrature

## Goal

Every integral of the kernel (area, mass properties, area sensitivity, arc length, area of a curve) converges wherever its integrand is integrable, at a cost that follows the roughness of the integrand and not the fineness of the decomposition the caller chooses. Occasion: 48 parts of the library (34 `Invalid`, 14 `ReferenceFailed`) failed because `area_sensitivity` did not converge (see [sketch-spline.md](sketch-spline.md), Open points, and [library-goal.md](library-goal.md)).

## Principle

**The target of an integration is a bound on the sum of the error estimates of all its pieces.** As long as the sum is above it, the piece with the largest estimate is split (interval halved, cell quartered). Not: each piece against its share of the target by length or area. The share by area demands of a cell that covers a kink of the integrand along a line an error in proportion to its area; but its error falls only with h³ (kink like |x|, cell of width h), its share with h², so that the width of the cells at the line becomes proportional to the target and their number inversely proportional. With the sum as the bound, the cells along the line carry the target together: error g · h² · L ≤ target, the number of cells grows only with the square root of the reciprocal of the target.

**A piece is refined in degree before it is split.** Every piece is integrated by nested rules, each of which evaluates only the nodes the one before did not: first the 7-point Gauss rule (49 nodes on a cell, the tensor product), then the 15-point Kronrod rule (225 nodes, of which 176 are new). Each stage returns its higher rule and estimates the error of its lower one: the Gauss stage by the difference to the interpolatory rule on five of the Gauss nodes (0, ±0.7415, ±0.9491, degree 5; of the three symmetric choices of five Gauss nodes the only one with positive weights), the Kronrod stage by |K15 − G7| as before. The piece with the largest estimate goes from the Gauss to the Kronrod stage; only at the Kronrod stage is it split. A piece over which the integrand is nearly a polynomial of low degree (every cell of a plane, where the moments are of degree 4 and 3 in the coordinates of the square; a small part of a triangle in a span of a fitted surface; a side whose curve is its chord) is done with the 49 nodes. A piece that needs the Kronrod rule costs the same 225 evaluations as before, and its estimate is the same. The estimate of each stage is the error of a rule of lower degree than the one it returns (5 for 13, 13 for 23), as it was at the single stage: for an integrand smooth over the piece the error of the lower rule exceeds that of the higher by orders, so the estimate overstates the error of what is returned at both stages.

**An integration can start with several pieces** (the parts of a triangle in the cells of the spans of a surface, `integrate_triangle_in_cells`). They share the target by the same rule, and each piece brings a budget of `QUADRATURE_MAX_INTERVALS` splits; the budget is a bound on the cost that must not depend on the number of spans.

**Every piece starts where the integrand is smooth.** The estimates of the nested rules hold for an integrand that is smooth over the piece; across a jump of the integrand or of one of its derivatives they converge slowly and may understate the error of a piece by far. The callers therefore cut what they integrate at the lines where the integrand may lose smoothness before the first stage: a triangle of a face in the span areas of its surface, a side of a face between chord and curve (`density_by_triangles`) in cells between the joints of every order of the surface that its columns cross, and in strips between the spans of its curve and the places where an end of a column, on the chord or on the curve, passes such a joint. The joints come from `Surface::joints_in`, the places on the curve from its intersection with the line of each joint. Signed off and built on 2026-12-15 on the user's instruction to sign off design decisions alone: before, a side was cut only at the joints of the first order and only where its chord crossed one. The Hollow of the lofted grip `grip-shelled-cut-at-parting-plane` then did not measure: its offset of the loft has joints of the second order at every knot of the sections (the density |O_u × O_v| continuous, its derivative jumping) and at the joins of the weights, and sides along the cut crossed them. A disc on the offset of a winding sheet (the test `the_area_of_a_face_converges_where_the_regions_of_its_sides_cross_joints_of_its_surface`) with cells at the joints alone was 8.6 · 10⁻¹¹ off at the target 10⁻¹¹ (the estimates eight times too small); with the strips at the crossings of the curve it is exact to 5 · 10⁻¹⁵ at every target down to 10⁻¹³.

**The area, the centroid and the mass properties of a face are integrated along its boundary** (`kernel/crates/analysis/src/columns.rs`). By Green's theorem ∬ f du dv over the region of the face is −∮ F du along its boundary, run with the face on its left, with F(u, v) = ∫ f(u, w) dw from a base line v₀ to v: the integral of the column at u between the base and the boundary. A piece of the boundary with its columns is the image of a rectangle, and one adaptive integration (`Quadrature::integrate_columns`) takes the rectangles of all pieces of a face together, with one target. There is no triangulation, no region between a chord and its curve, and no cell for the inside of the face: a cell per smooth piece of the boundary, and per joint of the surface that its columns cross.

- *What a column shares.* The nodes of a cell lie on lines of one u and are evaluated on a grid (`SurfaceEval::derivatives_on_grid`). A NURBS surface computes its basis once per line and weighs its rows of control points once per run; every other type still evaluates point by point.
- *Exact columns.* A plane, a cylinder, a cone and an extrusion are straight along v, so the density of a moment is a polynomial of degree 3 or 4 in v: the Gauss–Legendre rule with the fewest nodes exact for it (two or three, one for the area) replaces the nested rule across, and only the pieces of the boundary are refined.
- *The base.* On those four it is the lower end of the range of the face, on which half of the boundary lies in most faces and has no columns. On every other surface it is the middle of the range: the columns of a face that is a band along u then stay in the face, beyond which its surface may fold.
- *Where there are none.* A face that closes along v (a band around the tube of a torus, a whole torus) has no F. It keeps the triangles and the regions between chords and curves (`density_by_triangles`), as does a face whose columns do not converge within 64 cells per cell to start with: where the columns run over a fold of the surface beyond the face, the cells along the fold would go into the thousands, and the triangles keep to the face.
- *Which densities.* Only polynomials in the point and the area vector, which are smooth where the surface is. The density of the area sensitivity is the length of a curvature and has a kink along every line of inflection. A column has such a kink at one place of all its nodes, and on a profile that winds regularly every cell has it at the same place; the estimate |K15 − G7| of a kink depends on that place and vanishes at some while the error stays. For 21 equal kinks |x − p|, one per cell, p at random (600 tries), the error over the target was 0.66 in the middle, 5.6 at 90 % and 171 at worst for a target of 10⁻⁴, and 12,000 at worst for 10⁻⁶. In triangles the line of a kink runs across the cells at changing places, and the errors of the estimates average out. The area sensitivity therefore keeps the triangles.

**A target can be relative** (`QuadratureTarget::relative_or_absolute`): the sum of the estimates at most the larger of an absolute bound and a share of the magnitude of the integral (largest component). That is the target of a quantity needed to a number of digits, independent of its size; the absolute bound keeps an integral near 0 from chasing the rounding noise of its integrand. A share of a target (`QuadratureTarget::share`) divides the absolute bound and keeps the relative share: parts that each meet their target together meet the target of the whole if their integrals have one sign; otherwise the absolute bound plus the relative share of the sum of their magnitudes.

**Determinism:** Estimates of equal size are split by the integration in the order in which the pieces were created; at the end they are summed in this order. The running sums of the estimates and of the integrals are formed anew before the end, so that the rounding of the subtractions does not decide. An estimate NaN fails immediately.

## Cases

| Site | Before | Now |
|---|---|---|
| `Quadrature::integrate`, `integrate_2d`, `integrate_triangle` | each piece against its share by length or area, 1000 pieces | sum of the estimates against the target, 1000 splits |
| `Quadrature::integrate_triangle_in_cells` | one integration of its own per part with the share by area and 1000 pieces each | one integration over all parts, 1000 splits per part |
| area, centroid and moments of a face (`face_integral`) | triangles and sides, the target in equal parts | the columns of its boundary, one integration with one target; by triangles where it has none |
| density with kinks, face without columns (`density_by_triangles`) | target in equal parts per triangle and side | unchanged (absolute part by count, relative part stays) |
| area, mass properties, arc length | absolute target | unchanged, absolute |
| `area_sensitivity` in the library (`measured`) | absolute 1% of the diagonal | 1% of S, at least 1% of the diagonal |

The area sensitivity S = ∫ √(2(κ₁² + κ₂²)) dA + ∫ θ ds only scales a tolerance that needs two digits. Its density is nowhere negative, so the relative shares of the faces and edges add up to that of S (except for the corrections of the sides between chord and curve, which can be negative but are of the size of the sagitta). The assumption of the absolute target that S is a few times the diagonal (cube about 5·L, sphere about 7·L) does not hold for the extrude of a spline that runs back and forth: there S is a multiple of that, and the absolute target demanded digits nobody reads.

## Measurement (2026-11-22, on `214125198`)

Cause, measured on the parts:

- 00127058 (extrude of an `InterpolatingSpline`): S = 6680 with a diagonal of 175. The density √2·|κ|·|S_u × S_v| has roots with a kink along the inflection lines (e.g. u = 0.2993 and 0.3221 on one face), knots of the spline in between. Share of the target per triangle about 10⁻⁴; a sub-triangle over a kink needed more than 1000 cells. The smoothing √(2(κ₁² + κ₂²) + ε²) with ε from the share of the face changed nothing, because the zone it resolves is as wide as ε / g and thus again proportional to the target: the same number of cells.
- 00867384: with the sum as the bound alone not yet: S = 8939 with a diagonal of 111, the target 1.11 is 1.2 · 10⁻⁴ of S; a face with 178 triangles and 178 sides needed 32,152 cells. With the relative target it converges.
- 00184006: A first version gave the parts of a triangle 1000 splits together; a triangle on the NURBS surface of a revolve, cut at 46 knots in u, needed more. Hence the budget per part.

Runs (`--jobs 6`, comparison with `kernel/library/results` on main):

| Selection | before | after |
|---|---|---|
| the 48 parts | 34 `Invalid`, 14 `ReferenceFailed` (S does not converge) | 37 `Correct`, 9 `ReferenceFailed` (7 `Fit` of the reference does not converge, 1 `Unbounded`, 1 bug of the tessellation of the reference), 2 `Built` (number of bodies, center of mass) |
| 500 parts `Correct` on main | 500 `Correct`, 93.5 s | 500 `Correct`, 93.1 s |
| 10 parts `Built` with wrong area | 10 `Built` | 10 `Built`, tolerance different at most in the 6th digit |
| 306 parts of the original run (35 with S, 265 `Correct`, 6 `Built` with area), `--jobs 4` | – | no regression, 1 better (00297350); 34 of the 35 now fail at the STEP reader (`SURFACE_OF_LINEAR_EXTRUSION`) |

## Measurement (2026-12-09, the nested stages)

Evaluations of the surface by the area and the mass properties of all part tests (`every_part_test_of_the_repository_passes`), by the kind of the surface, triangles and sides on lanes:

| Surface | triangles | evaluations per triangle, before / after | sides | evaluations per side, before / after |
|---|---|---|---|---|
| plane | 55,401 | 225 / 49 | 60,877 | 336 / 178 |
| cylinder | 47,638 | 237 / 194 | 51,490 | 396 / 93 |
| sphere | 3,312 | 1005 / 856 | 3,367 | 2039 / 498 |
| torus | 13,222 | 506 / 434 | 15,030 | 822 / 214 |
| NURBS | 20,487 | 3167 / 1556 | 39,123 | 304 / 70 |
| blend | 11,487 | 9660 / 3475 | 14,885 | 2791 / 991 |
| loft | 2,464 | 2259 / 1096 | 3,224 | 1415 / 318 |
| all | | 347 M evaluations / 140 M | | |

A triangle on a blend is cut into 43 parts in the span areas of its surface on average, on a NURBS surface into 15; at the Gauss stage a part costs 49 evaluations, so most of what is left there is the number of parts. All part tests pass with their snapshots unchanged within their tolerances.

## Measurement (2026-12-22, the columns)

The area of a box takes 42 evaluations of its planes. The kernel's sweeps over random solids, whose checks measure volumes and areas, fell by 88 of 393 CPU seconds. The columns agree with the triangles to 2 · 10⁻⁹ in units of the size of the face on twenty kinds of faces, a ball without a loop, the rest of a sphere around a notch, and discs on an offset, a spline and a round among them (`columns_give_what_the_triangles_give_on_every_kind_of_face`). Nine part snapshots were approved again for counters beyond their tolerance; no measure in them moved by more than 2 · 10⁻¹² of itself.

## Open points

- The targets per triangle and side of a face that is integrated by triangles, and per face and edge of a body, are still distributed by count. The columns of a face share one target.
- A blend surface evaluates its cross section anew at every node of a column, although all have one u (`BlendSurface` has no `derivatives_on_grid` of its own). With one, a column would take one evaluation of the section instead of 7 to 15.
