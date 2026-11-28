# Adaptive quadrature

## Goal

Every integral of the kernel (area, mass properties, area sensitivity, arc length, area of a curve) converges wherever its integrand is integrable, at a cost that follows the roughness of the integrand and not the fineness of the decomposition the caller chooses. Occasion: 48 parts of the library (34 `Invalid`, 14 `ReferenceFailed`) failed because `area_sensitivity` did not converge (see [sketch-spline.md](sketch-spline.md), Open points, and [library-goal.md](library-goal.md)).

## Principle

**The target of an integration is a bound on the sum of the error estimates of all its pieces.** As long as the sum is above it, the piece with the largest estimate is split (interval halved, cell quartered). Not: each piece against its share of the target by length or area. The share by area demands of a cell that covers a kink of the integrand along a line an error in proportion to its area; but its error falls only with h³ (kink like |x|, cell of width h), its share with h², so that the width of the cells at the line becomes proportional to the target and their number inversely proportional. With the sum as the bound, the cells along the line carry the target together: error g · h² · L ≤ target, the number of cells grows only with the square root of the reciprocal of the target.

**An integration can start with several pieces** (the parts of a triangle in the cells of the spans of a surface, `integrate_triangle_in_cells`). They share the target by the same rule, and each piece brings a budget of `QUADRATURE_MAX_INTERVALS` splits; the budget is a bound on the cost that must not depend on the number of spans.

**A target can be relative** (`QuadratureTarget::relative_or_absolute`): the sum of the estimates at most the larger of an absolute bound and a share of the magnitude of the integral (largest component). That is the target of a quantity needed to a number of digits, independent of its size; the absolute bound keeps an integral near 0 from chasing the rounding noise of its integrand. A share of a target (`QuadratureTarget::share`) divides the absolute bound and keeps the relative share: parts that each meet their target together meet the target of the whole if their integrals have one sign; otherwise the absolute bound plus the relative share of the sum of their magnitudes.

**Determinism:** Estimates of equal size are split by the integration in the order in which the pieces were created; at the end they are summed in this order. The running sums of the estimates and of the integrals are formed anew before the end, so that the rounding of the subtractions does not decide. An estimate NaN fails immediately.

## Cases

| Site | Before | Now |
|---|---|---|
| `Quadrature::integrate`, `integrate_2d`, `integrate_triangle` | each piece against its share by length or area, 1000 pieces | sum of the estimates against the target, 1000 splits |
| `Quadrature::integrate_triangle_in_cells` | one integration of its own per part with the share by area and 1000 pieces each | one integration over all parts, 1000 splits per part |
| area of a face (`face_density_integral`) | target in equal parts per triangle and side | unchanged (absolute part by count, relative part stays) |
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

## Open points

- The targets per triangle and side of a face and per face and edge of a body are still distributed by count. One integration per face (all parts of the triangles and sides in one queue) would distribute the target there by roughness too; the measured parts did not need it.
