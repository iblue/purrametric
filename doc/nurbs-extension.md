# The reach of the extension of a NURBS Surface

**Status: rule B was signed off on 2026-12-08 and is built; the findings and the variants below were measured on `subd/integration` on 2026-12-07 with prototypes that are not kept.** It belongs to the rows Fillet, Chamfer, Hollow and Extend Surface of [subd-interop.md](subd-interop.md), to proposal S2 of the rule of the joints of a blend and to the rule of the continuation beside a Face. The code is `NurbsSurface::compute_regular_range` in `kernel/crates/geometry/src/nurbs_surface.rs`; the rules of the domain it feeds (canonical, conservative) are in the module `domain` of the same crate.

## Goal

A NURBS Surface is defined beyond the range of its knots, as a C2 transition and then a ray, and the kernel reads how far that continuation is surely regular as the domain of the Surface: one box, with a reason (`DomainLimit::Folds`) at each side that ends. Every operation that works at the boundary of a Face reads that box: the ball of a blend that touches a Face near its boundary, the foot of a point of an offset that lies beside a Face, the continuation of a boundary in Extend Surface; Freeform's nets over a Face's box with `extend` and with `shrink` off will read it as well once the box map is built ([freeform.md](freeform.md)). The goal is one rule for the box that takes no side from an operation because of a place far away from where the operation works, and that stays canonical (it depends on the definition of the Surface alone) and conservative (never larger than what is proven).

## Regularity on the original knot intervals

Before extending a Surface the constructor proves regularity over the original intervals. An unchanged piece inherits the proof from its previous net. For a polynomial tensor product, the partial derivative in each direction is a sum of the forward differences in that direction with nonnegative basis weights and strictly positive knot scale factors. At every parameter at least one weight is positive in each direction. Dividing by the sum of those weights including the scale factors puts the derivative inside the convex hull of its differences. This division preserves the direction of the normal.

Enclose the differences coordinate by coordinate, rounding the extremes outwards after subtraction. If any component of the interval cross product excludes zero, the normal cannot vanish anywhere on the patch. This costs O(pq) operations for degrees p and q and no allocation. A rational patch or an inconclusive bound still goes through extraction, the normal coefficients and subdivision. In particular a collapsed boundary has a zero difference, so the proof at poles remains necessary.

## Findings (2026-12-07)

**Where it shows.** The SubD cells of the pebble are bicubic patches, one Face each, joined by smooth Edges; the crease runs along them and at each of its 24 Vertices two smooth Edges end on it. At such a Vertex the contact points of a round beside the crease lie a few hundredths of a millimetre beyond the smooth Edge, on the extension of the cell. The Fillet of 0.4 mm on the crease fails with `Operation.Blend.TooBig` on Edge 183, at its start (t = 0), and the Hollow of the cut pebble with `Operation.Offset.VertexSplits` at Vertex 123.

**The Surface.** Face 78 (a cell on one side of Edge 183) is the patch whose control net is x(u, v) = X(u) · (1 − v), with X from −2.36 to −2.19 and y, z independent of v: every ruling along v ends in the plane x = 0 at v = 1. Its normal is X(u) · (0, −z′(u), y′(u)) up to a factor, which vanishes where X(u) does, at u = 17.15: the extension in u folds there and ends, as it must. Its regular range is

| Side | UMin | UMax | VMin | VMax |
|---|---|---|---|---|
| reach in the widths of the range of the knots (Face 78) | ∞ | 16.15 | **0** | **0** |

The sides in v are proven along the whole extension in u, up to the fold at 17.15 (`compute_regular_range`: first the sides in u along the knots in v, then the sides in v along the range in u as continued, corners included). The pieces next to the fold have numerators of the normal that tend to zero, they stay unproven, the side ends at the start of the first piece left unproven, and that piece touches the side: reach 0. Nothing is irregular near the Face: with the extension in u limited to one width, the sides in v reach ∞ (measured). The first order of the proof, u before v, is a precedence that comes from the order of the code: u keeps all its reach, v gets what is left.

**What the operations see.** The Newton of a cross section of the blend is bounded by the domain of the Surface (`Surface::search_bounds`); the cross section at t = 0 of Edge 183 has its contact point at v ≈ −0.009 (0.02 mm beyond the smooth Edge 177, on the extension), outside the domain, and the blend of the Edge has no cross section for t up to 0.005 and has one from 0.01 on (the contact points then lie 0.134 mm from the Edge on both sides). In the Hollow, the corner of Face 99 and that of Face 182 at Vertex 123 end where the image of a smooth Edge reaches the offset of the Face beyond the crease (`LiftedCurve::reaching`); its first point has no foot on the Face beyond the crease (Face 182 for the corner of Face 99, Face 99 for that of Face 182; `SolveError::Unheld`), the two corners have no point, and the triples of faces that contain a pair of tangent Faces get their point from the three distances, which is ambiguous within the zone of the touch (1.5·10⁻³ mm there): the point of the other corner. Neither triangulation of the fan passes; see [hollow.md](hollow.md). Extend Surface on the saddle fails with `SurfaceEnds` for the same reason (documented in [subd-interop.md](subd-interop.md) as the limit of the extension of NURBS patches at their boundary sides).

## Measured with prototypes

Each variant is a change of `compute_regular_range` only; the part tests are all 849 of the run (`cargo run -p pm-testing`), the Hollow and the Extend are those of `kernel/parts/subd/interop`.

| Variant | Fillet and Chamfer of the crease | Hollow of the pebble | Extend of the saddle | Other part tests |
|---|---|---|---|---|
| as it is | `TooBig` (Edge 183, t = 0) | `VertexSplits` | `SurfaceEnds` | – |
| the proof of the sides in v along the extension in u of one width only; the range reported as before (not sound: the box claims more than is proven) | `Check.EdgeTooShort` | builds | not measured | not measured |
| **each direction reaches at most one width of its own range, in the range and in the proof** | `Check.EdgeTooShort` | builds | builds | none of the 826 unchanged tests, all with a snapshot, changes; the 18 tests without a snapshot (17 of meownurbs, one of fillet) cannot be compared by the run: of the 17 meownurbs tests, written to a scratch copy with and without the cap, 7 differ in counters (up to 24 % in the BlendSections of one fillet test, most below 2 %; one counter that was 0 is 1) and in one centroid in its 16th digit, volume, area and counts are the same; the fillet test was not compared. Delete Face of the patched pebble does 2.6 times the Newton solves (still fails as expected) |
| the same at four widths | `TooBig` (Edge 236, t = 0.994) | `VertexSplits` | not measured | not measured |
| of the two orders (u first, v first) the one whose weakest side reaches farther | `Check.EdgeTooShort` | `VertexSplits` | builds | not measured |

The order does not decide: in the better of the two orders Face 99 (a cell of the Hollow) still reaches only 0.035 widths across its side u = 1, while its extension in v reaches 9.2 (a fold at 10.2), presumably the same coupling in the other direction. At four widths the pebble still fails (Fillet `TooBig` on Edge 236, Hollow `VertexSplits`); the cause was not looked at, presumably another cell whose fold lies within four widths.

## Rule

**Signed off on 2026-12-08 by the coordinator of the SubD goal, under the user's sign-off of all open decisions of that goal: rule B.** It follows from the principle without a number; rule A would add a constant fitted to one case, rule C contradicts the module `domain`. The second decision below (two changes of support closer than the minimum size) is signed off with it as the existing rule of the minimum size applied to phase B: an object not surely longer than the minimum size is no object, so two changes of support that close are one change at one cross section on which both sides change at once.

**No side of the extension is given up for a place of the other direction that no operation near the Face reaches.** The domain is the box in which both directions are proven together, and its reaches are chosen by one rule instead of by the order of the proof. Three rules satisfy that; they differ in what they cost and what they keep.

| Rule | What the reach of a side is | Constant | Cost | Keeps |
|---|---|---|---|---|
| A, the reach in widths | at most `EXTENSION_REACH_WIDTHS` widths of the range of its own direction, and what the proof of the box allows | one, with a derivation (one width is the transition of a patch of one span) | as today | canonical, conservative; the long rays are gone: Extend Surface by more than the widths fails with `SurfaceEnds` |
| B, the same reach | the largest ρ for which the box with ρ widths on every side that is continued is proven, and no more than that side alone reaches | none | a search over ρ by halving, each step a proof over the pieces of the box, once per Surface (the result is cached as today) | canonical, conservative; no side gets less than any other, the long rays of surfaces without a fold stay |
| C, the reach along the request | what the pieces within `within` of the request allow | none | a proof per request, cached per piece | not canonical: two requests contradict each other, which the module `domain` forbids |

Table of the cases of a side, the same for A and B:

| The side | Reach |
|---|---|
| the direction is periodic, or the side is a pole | none, as today |
| the side alone is regular without end and so is every side of the box | unlimited (B), or the cap (A) |
| the side alone folds at L | at most L |
| the box with ρ widths on every side is not proven | ρ is lowered until it is (B), the cap lowered to the largest proven (A) |

Rule B is the one that follows from the principle without a number. Rule A is B with ρ fixed; the measured effect of A at one width is in the table above.

## What the rule does not solve by itself

With the reach fixed the round of the crease passed phases A to C and failed the check at the end of the feature: `Check.EdgeTooShort`, eight Edges of 9.556·10⁻⁵ mm, at four of the 24 Vertices of the crease (x = ±2.34, y = ±5.26). Each is the contact curve of a piece of the blend between two changes of support: on one side the contact curve crosses the smooth Edge 177 at t = 0.0085699, on the other it crosses 197 at t = 0.0086104, 4.05·10⁻⁵ of the parameter, 9.556·10⁻⁵ mm of the Edge, apart. The piece between them is shorter than the minimum size (10⁻⁴ mm, ten linear resolutions) and no object of its own: the rule "an object not surely longer than the minimum size is no object, two places that close are one" holds in phase A for the places of a run-out (the rule of the run-out of a blend, consequence 3) and is not decided for the changes of support of phase B or for sewing (the rule of the joints of a blend, open after the rule, point 1). The two changes would be one change at one cross section on which both sides change their support at once; `walk_beyond` changes one side at a time. That is a second decision, with its own table (proposal M of the rule of the joints of a blend, built).

## Built

`NurbsSurface::compute_regular_range` proves the sides alone along the range of the knots of the other direction, and then the box with r_i = min(L_i, ρ w_i) on every continued side, in either order of the directions; ρ is found from the widest reach a side has alone, doubled while the box is regular and halved to a thousandth of ρ, the precision with which the proof places the end of a side (`PROOF_PRECISION`). A side that reaches its own end is asked for a thousandth inside it, because the proof stops at the supremum of what it proves. The reach of a side along one piece of the other direction is kept for the next box of the same search. The case table of the sides is in the module comment of `nurbs_surface.rs`.

**Measured.**

| Surface | Regular range (UMin, UMax, VMin, VMax), in widths |
|---|---|
| the cell of the pebble (Face 78), before | ∞, 16.15, **0**, **0** |
| the same cell, rule B | ∞, 16.148, ∞, ∞: only the side across the end of its net keeps the fold it has alone; the box is regular without a search |
| a bilinear patch whose Jacobian 1 − (u + v) / 20 vanishes on a line across the corner of every box wider than 9 | 9, 9, 9, 9 to a thousandth: each of the sides UMax and VMax alone reaches 18, and the box of both is regular up to 9 widths |
| a fan whose rays meet at 1 / a | the side across the rays keeps its fold at 1 / a − 1, the others are ∞ (the box of rays that do not fold) |

The result is that of the copy moved by a rigid motion and that of the copy with its two directions exchanged, up to the rounding of the arithmetic (unit tests of `nurbs_surface_tests.rs`).

**Cost** (`cost_tests.rs`, the cage of 10⁴ faces with 200 irregular Vertices, dev profile, one thread; printed, not asserted): the regular range of every surface takes 5.2 s for the 1350 merged surfaces and 7.9 s for the 15000 surfaces of the single cage faces, against 4.9 s and 10.5 s before; 750 of the 1350 and 1950 of the 15000 had a box of their sides alone that was not regular and needed the search for ρ, with 15 proofs of a box per search. The value is cached once per Surface, as before. In a part the larger domain costs where an operation searches the extension in vain: the Delete Face with Patch of the pebble, which fails with `DoesNotClose`, takes 460 ms against 150 ms, 173 ms of it in the corner points of its skin, with the same result.

**The pebble.** The Fillet and the Chamfer of 0.4 mm on the whole crease, the Hollow of 0.8 mm of the cut pebble and the Extend Surface of the saddle rim build and agree with the estimates of [subd-interop.md](subd-interop.md): the Fillet and the Chamfer through proposal M of the rule of the joints of a blend for the two changes of support 4·10⁻⁵ of the parameter apart, the Hollow and the Extend Surface with the reach alone.

## Open

The effect of rule B on the library of 445 parts and on the time of a whole part was not measured beyond the part tests of the repository.

**The box takes the weakest place of a side** (measured on 2026-12-07). The biquintic caps at the corners of valence 3 of the pebble reach 0.705 widths (VMin) and 0.728 widths (UMin) beyond their cell in the box of rule B, because at u ≈ 0.2 of the side the normal of the extension has turned by 90 degrees from the normal at the side at 0.71 widths, a near fold (the sine of the angle between the two partial derivatives falls to 0.07 to 0.09, it does not reach 0 up to 2 widths). The near fold lies farther out where u is larger, at 1.16 widths at u = 0.5, and the extension there has its normal within 90 degrees of the one at the side up to 1.15 widths. The Delete Face with Patch of a cap cell needs the extension of the two neighbouring caps at 0.749 widths beyond the middle of the side: 6 % and 3 % beyond the box and inside the region in which the extension is regular, see open point 3 of [delete-and-patch.md](delete-and-patch.md). A box gives no place its own reach; a domain that is a region, or a second query along a curve, would. Not decided; the rule above stays as it was signed off.

**A second place that needs a cap beyond its rim** (measured on 2026-12-08). The Fillet of 1 mm round the rim of a bore through the wall of a pebble ([subd-interop.md](subd-interop.md)) has its ball on the cap of a corner of valence 3 with its contact point 0.56 to 0.61 widths beyond the rim at the cap's side u = 0, inside the box of 0.718 widths in that direction, and its cross section stops converging at 0.607, where the Fillet failed as `TooBig` (the blend of the Edge on its two Faces before any change of support). Whether the near fold above is what stops the Newton of the cross section there was not looked at. Decided by the signed-off proposal S2 of the rule of the joints of a blend (row 5, built on 2026-12-08): where the blend on the Faces of the Edge has no cross section, the ball stands on the Face its neighbour at the joint gives it, and the Fillet builds without asking the extension of the cap beyond its rim. The box that takes the weakest place of a side stays open as above; this Fillet does not need it. Nor do its larger radii (measured on 2026-12-08, [subd-interop.md](subd-interop.md), the larger radii): from 1.15 mm the round fails with `TooBig` because its band folds (1.15 to 1.25 mm) or no ball fits between the bore and the sides of the corner (from 1.3 mm), on the Faces beyond the cap the seed stands it on; the extension of the cap carries none of it, and no reach of it would change that.

## Regularity at a collapsed side

A pole ends the domain. The test for a regular interior and the limiting normal use the same order of vanishing of the normal numerator. At a side of constant v the following rules apply. Exchange u and v and reverse the cross product at a side of constant u.

| Control rows parallel to the side | Factor removed from the Bernstein numerator | Normal at the side before normalization |
| --- | --- | --- |
| The outer row varies | None | Sᵤ × Sᵥ |
| The outer row collapses to a point | Distance to the side | Sᵤᵥ × Sᵥ at the lower end and its negative at the upper end |
| A Surface of degree at least two across the side has its first two rows each collapsed to a point with one weight | Squared distance to the side | Sᵤᵥᵥ × Sᵥ at either end |

In the last case Sᵤ and Sᵤᵥ vanish along the side. The first possible contribution to Sᵤ is quadratic and has the same sign at either end. The reduced coefficients must still prove regularity, including at the pole. A vanishing transverse derivative or a higher order collapse fails this proof. With weights that change along one of the two rows the transverse derivative is not constant, although both are points; a turned curve has the weights of the curve at every angle, so they do not change.

The constructor records four flags per Surface. Only a collapsed side needs an additional scan of its adjacent control row. Each patch touching such a pole takes one extra linear pass over the normal coefficients. Evaluating a normal there needs derivatives through order three. See also the [Sweep cases](sweep.md).
