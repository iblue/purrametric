# Offset surface

This document specifies how the kernel represents the surface at a distance from another: the goal, the principle, the tables of cases, the costs, the stages and what is open. The rules of the skin that uses it (Offset Surface, Thicken, Hollow) are in [surface-features.md](surface-features.md#offset-surface-and-thicken) and [hollow.md](hollow.md). How the code is documented is in [writing-docs.md](writing-docs.md).

## Goal

The offset of a surface S by the distance d is the surface O(u, v) = S(u, v) + d · n(u, v). For plane, cylinder, cone, sphere and torus, O is again a surface of the same kind. For every other surface (NURBS, extrusion, blend, sweep, loft, guided loft) O used to be a fit: a NURBS that meets S + d · n within `FIT_ACCURACY`. That is slow and bloats everything that comes after (see [Occasion](#occasion)).

The goal is the **offset surface as a procedural type of its own** `Surface::Offset`: it consists of the base surface and the distance, evaluates exactly and costs one evaluation of the base. No fit, no control points, no deviation.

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
| Chamfer with straight sections and a regular normal | Offset over the original sections | (u, v) | 0 |
| any other that has fourth derivatives | the offset surface over it | (u, v) | 0 |
| Round of constant radius r between two Surfaces without a runout | Round of radius r ± d between the offset supports, along the same Edge, or a radial fit as below | (u, v) | Measured against points displaced along the radii of the original sections |
| any other | fit of S + d·n over the region (`NurbsSurface::fit`) | (u, v) | the measured one of the fit |

**A slope change on the displaced Surface.** The tangent extension of a section Curve can match its first derivative at a join while changing its second derivative. The normal of a Loft through such sections is continuous at the join but its derivative can jump. A displacement along that normal inherits the jump. Simple knots make a cubic fit C2, so the transition needs narrow spans on both sides of the break. Repeatedly halving every span affected by the error can spread the refinement across a large patch.

For each retained interior break t, let D(h) = P(t − h) + P(t + h) − 2P(t) for the displaced Points at fixed transverse parameter. The leading terms are h times the jump in the first derivative and a quadratic term. The difference 4D(h/2) − D(h) eliminates the quadratic term. The inner step h/2 is the geometric mean of the shorter adjoining span and the parameter resolution at t. Both steps must fit inside half that span. Use the largest length of the difference at the ends and the middle of the transverse range.

| Observation | Initial knots |
|---|---|
| Unavailable probe or departure within fit accuracy | Keep t |
| The estimated tangent separation reaches fit accuracy at distance w and the check samples fit | Keep t and add t − w and t + w |
| The samples would coincide within parameter resolution | Keep t |

This takes at most fifteen extra evaluations and two knots per interior break. Every resulting span still goes through the full fit, deviation and regularity checks. The [offset side](../kernel/parts/bugs/offset-the-opposite-side-of-a-deformed-sheet.test.toml) and the [tilted sides at 2 mm](../kernel/parts/bugs/hollow-a-tilted-freeform-side-by-two.test.toml) exercise the intersections at these joins.

**Ends of a fitted offset.** The range requested of a displaced Surface can extend just past a knot of the base. Fitting a separate span for a strip narrower than the linear resolution can amplify position errors in the derivatives that a later extension uses. Keep both ends of the range. Merge a terminal span into its neighbour only if the displaced chords at both sides and the middle of the opposite range all fit inside the linear resolution. Keep interior spans and any span whose displacement cannot be sampled. Check the fit again at crossings of every omitted knot with all original breaks across it, including other omitted knots. These measurements count towards the reported deviation and must meet the same fit accuracy. For m by n spans this costs O(m + n) chord samples and storage, plus O(kn + lm) evaluations for k omitted rows and l omitted columns.

**Offset of a chamfer.** The section S(u, v) = M(u) + v X(u) is linear across the chamfer. Only M⁽⁴⁾ + v X⁽⁴⁾ and X⁽³⁾ contribute to its fourth derivatives. Evaluate them on the same quintic piece as the position and use the existing bounds within each piece. A third derivative can jump at the join, so the offset retains the joint. Evaluating a point requires one binary search in the section fit and constant work on the selected piece, without allocating a new control grid. This matters when offsetting a round supported by the chamfer. Fitting a second Surface to the chamfer introduces small variations in the normals, which multiply the number of sections needed to follow the support and the number of control points on later intersections.

**Offset of a round.** The centres and radii of the original sections determine the displaced points. A new round between the offset supports can represent this image directly. On nested rounds, the contact curves of the rebuilt supports can move enough that the section solve follows a different branch or ends before the start of the required interval.

| Condition, in order | Result |
|---|---|
| The base lacks a required section, the changed radius reaches zero within resolution, or a support has no offset over its contacts | Propagate the original error |
| The new round has a geometric limit in its core or a domain limit other than a missing section during extension | Propagate the limit |
| The new round covers the region and agrees with the displaced points within linear resolution at the midpoints of the spans of both rounds across the band | Keep the round and its measured deviation |
| The section calculation is inconclusive, an extension lacks a section or the measured error exceeds resolution | Fit the displaced points using the original sections over the requested region |

The radial fit uses the same sampling, periodic closure and error control as the general offset fit. It requires a resolvable extent in both parameters and checks both principal curvatures at every sample. Missing original sections, focal points and a failed fit remain errors. The last row of section data occupies two vectors and one parameter plus the cache tag on the stack. Each row of new samples needs one section solve, each sample one evaluation through second derivatives. The grid and spline storage are those of the general fit.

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

For a Curve carried by an offset Surface, the chain rule gives the speed bound and the bound on acceleration over the same reached rectangle. A box for the derivative intersects the speed cube with the cube about the middle derivative whose radius is half the parameter span times the acceleration bound. The two bounds share one subdivision of the underlying Surface. If the acceleration or the composed speed is unbounded, the independent speed estimate over the PCurve box remains available. This also applies to Curves on other Surfaces.

A Loft of two sections interpolates linearly in v. Among the third and fourth partials, the only nonzero terms have at least two derivatives in u. The bounds for these rows use the same section derivatives, weight ranges and outward rounding as the full table. They keep the same unbounded pure fourth derivative in v across structural spans. They need no boxes of the section Curves or their first derivatives, and the two section rows fit on the stack. Use the full table for more sections and wherever the weight bounds do not certify zero higher derivatives, including on continuations affected by rounding.

### Reusing the geometry of an offset family

**Goal.** Reduce first construction and preview time for Shell without changing the model, its tolerances or the meaning of an unresolved proof.

**Principle.** On a fixed patch every member of the family is S + d n. Compute bounds on the base geometry once, then evaluate them at the requested signed distance. Geometry, parameter range and orientation determine the bounds. A previous successful build, adjacency or a sample alone never certifies a different request.

**Open work.** Chord bounds can already be reused on identical rectangles. Reuse across edits with different trim ranges would require bounds valid on the new regions. A reusable topology also needs proof of all the intersections at the openings and all trim changes over the interval. Until then the existing intersection, trimming and topology checks remain responsible for them. Reusing the display mesh would require separate checks of its deviation and its boundaries.

#### Local regularity

Let J be the two columns of first derivatives at the centre, H a second derivative there and n₀ the unit normal. Write G and B for the first and second fundamental forms at a variable point of the piece, n for its unit normal, Δ for change from the centre. In a basis orthonormal in G, the eigenvalues of G − d B are 1 − d κᵢ. Thus a positive definite lower bound on this quadratic form over a regular piece certifies every distance between zero and d.

1. Bound the changes of both columns of J by the second derivative bounds times the parameter reaches. The rows of the inverse on the tangent plane have lengths |Sᵥ|/|Sᵤ × Sᵥ| and |Sᵤ|/|Sᵤ × Sᵥ|. The sum s of column changes times corresponding row lengths gives |ΔJ w| ≤ s |J w|. For s < 1 the base stays regular. Since n annihilates J + ΔJ, its projection onto the original tangent plane has length at most s. It stays in the same hemisphere by continuity, so 1 − n·n₀ ≤ s² and |n − n₀| ≤ √2 s.
2. Expand G = (J + ΔJ)ᵀ(J + ΔJ). Omitting ΔJᵀΔJ gives a lower bound in quadratic form order. Retain the signed linear terms of ΔJ and enclose their Taylor remainders with third derivatives.
3. Decompose H = J c + b n₀ using the same inverse. Then n·(H + ΔH) = b n·n₀ + n·(ΔH − ΔJ c). Project the linear part of the parenthesis onto n₀. Enclose the remainder using the turn of the normal, the remainder of ΔJ and the fourth derivatives for ΔH. Twice the first-order bound on |ΔH| also bounds its remainder when a third derivative jumps.
4. Subtract the affine forms with the same parameter displacement in all entries. At each of the four corners, require both diagonal lower bounds positive and their product greater than the squared largest off-diagonal magnitude. For any admissible error the value inside is a convex combination of the four matrices with that error. Positive definite matrices form a convex set. Independent extrema of the entries would lose this correlation on skew parameterizations.

One enclosure costs one evaluation through third order, higher derivative bounds and constant arithmetic. It occupies 304 bytes on the stack. The computation uses outward interval arithmetic with the same contract for derivatives as the Taylor patches. A piece with an inconclusive bound is halved along the direction contributing more to the change of J. The enclosure is independent of d. Each regularity check builds its own enclosures.

#### Separation

Every direction a has the enclosure a·S + D (a·n) for the signed distance interval D. The box of the base patch supplies the first interval and its normal cone supplies the second. An interval gap larger than the combined tolerances rules out contact on the entire patch pair. Overlap leaves the question open.

The [Hollow](hollow.md) nesting test and other Face separation queries use this on the base tree with D = [d, d]. Every tree node retains its base geometry. Each pair uses temporary axis-aligned and oriented boxes. For a patch, each coefficient lies in the oriented box, so projecting the coefficients directly onto an axis of the other box gives a contained interval up to rounding. Use the axis normal to the quadrilateral of the patch corners on each side. The range is enlarged by the positional deviation, the interval of the normal displacement and the existing rounding margin for the separating axis test. The gap must still exceed the tolerance.

| Available position enclosure | Projection along any test axis |
|---|---|
| A box | Project the box. |
| A patch with a deviation bound | Project the convex hull of the coefficients and widen by the deviation. |

A restriction of a parent patch inherits its error. When the bounds overlap, ask both pieces for their own approximations before subdividing the larger piece. A fresh enclosure can certify the gap without propagating the parent error through its entire subtree. All the projections are independent sufficient bounds on the same minimum distance. No assumption about neighboring Faces or their trims enters this calculation.

Nesting has one independent read-only question per inner wall. The parallel scheduler joins the answers and their traces in wall order through the first failure. Each wall owns its mutable trees. An index of outer Face boxes includes the corresponding shared Face wherever there is one, so it also finds walls that border the shared Face. Expanding the query by the largest possible pair tolerance only adds candidates. Each candidate gets its own pair tolerance and the same checks of its openings. Only after every wall passes may the operation change topology.

#### Separation within a normal family

**Goal.** Prove the gap of a thin wall without having to shrink spatial boxes to the thickness of the wall.

**Principle.** On a rectangle containing both parameter ranges, take any p and q, the chord c = S(q) − S(p) and either endpoint normal n. Certify |c|² ≥ 2 R |n·c| for every such pair. Then for either sign of d with |d| ≤ R the squared distance |c − d n|² is at least d². A member of this family lies at least |d| from the base, even at unrelated parameters. The reverse triangle inequality gives a gap of at least ||a| − |b|| between two members for R = max(|a|, |b|). A smaller radius suffices to prove separation at tolerance ε. Write D = max(|a|, |b|), E = min(|a|, |b|). Require D − E > ε. Take R = (D + E + ε) / 2 rounded up. For distinct parameters the chord proof is strict, so a point at R on the side of D has distance greater than R from the other base point. Moving it to D and moving the other point by E leaves a gap greater than R − (D − R) − E ≥ ε. If upward rounding carries R past D the full distance bound applies. Equal parameters already have gap at least D − E. This argument covers both signs.

Both the spatial enclosures and the chord inequality give lower bounds on the same minimum distance. The chord inequality requires exactly the same base definition. It covers the whole rectangle squared, including pairs on opposite sides of its diagonal and the rim. It never follows from the local curvature test alone.

| Bound on a pair of parameter rectangles | What it certifies |
|---|---|
| The lower bound on ‖c‖ exceeds 2 R | The inequality follows from the Cauchy–Schwarz inequality. |
| The lower bound on ‖c‖² exceeds 2 R times an upper bound on both absolute normal projections | The inequality holds for the entire pair by the position boxes and normal cones. |
| On the joint rectangle the lower bound on the chord quadratic form is positive definite | The inequality holds in both directions, including arbitrarily short chords. |
| No bound suffices | Subdivide, or leave the answer open if a bound is unavailable, the parameters cannot be divided or the pair budget is exhausted. An open answer keeps the full intersection search. |

For the quadratic form, write h = q − p and A = ∫₀¹ J(p + t h) dt. Then c = A h. Taylor's integral remainder and n(p)·J(p) = 0 give 2 n(p)·c = hᵀ B h with Bᵢⱼ = 2 ∫₀¹ (1 − t) n(p)·Sᵢⱼ(p + t h) dt. The weights in both averages integrate to one. Hence |Bᵢⱼ| ≤ sup |Sᵢⱼ|. The affine metric bound used for regularity also bounds AᵀA, since the linear displacement averages to the displacement of the midpoint and the remainder stays within the same bounds. Drop the positive semidefinite square of the averaged change of J. Test the same four corners with the symmetric intervals for B. Reversing the chord gives the other endpoint. At p = q both sides vanish.

Use one binary tree on the joint rectangle. Splitting a rectangle paired with itself gives two diagonal pairs and one unordered sibling pair. For distinct rectangles split the one with greater tangent variation, along the direction contributing more. Every bound is independent of traversal order. The same pair budget as the spatial test limits the work. Only enclosures indexed by the exact base and rectangle are reusable across distances. Previous outcomes and rounded parameter keys would make the answer depend on the sequence of edits.

### Regularity

The producer (`offset` with surface, distance and region) gives the offset surface only where it is regular over the whole region:

| Check | Error |
|---|---|
| the base is defined and regular over the region, without a pole | `SurfaceEnds` with the reason of the base |
| at the middle of the region both factors 1 − d·κᵢ are positive, and what remains of the radius of curvature is a surface at the linear resolution: longer than the smallest size of a feature, 10 resolutions, by more than one resolution (`Principal::radius_clears`, since 2026-11-26; before one resolution) | `Focal` |
| over the whole region the base stays regular and G − d B is positive definite by the [local proof](#local-regularity) | `Focal` where twelve halvings do not suffice or a centre fails the radius check |

The remaining radius check applies at the centre of every visited piece. The proof of positivity covers the entire piece. The fit keeps its sample.

**A Face may leave the region its offset was proven over**, when an operation puts it onto more of its Surface. Then the fold check of the analysis asks it (`AnalysisWorld::fold_check_faces`). Its normals cannot tell: `normal` and `normal_cone` of an offset surface are those of the base on both sides of a centre of curvature, while S_u × S_v turns over there. So the check asks for the centres themselves, cell by cell of the Face: one look of the proof above (`OffsetSurface::regularity_in`), which the producer halves up to twelve times and the check down to the smallest size of a feature. The size of a cell is that on the base, since an offset on the axis of a round has no width there.

| One look at a cell of the parameter plane | What the check does |
|---|---|
| both factors 1 − d·κᵢ are positive everywhere in it | the cell holds no fold |
| the cell lies wholly outside the Face | nothing |
| at its middle a centre of curvature is reached, and that middle lies inside the Face, clear of its Loops by the smallest size of a feature | tells the Face as folded |
| the bounds over the cell are too wide, and it is larger than the smallest size of a feature | halves it in the direction in which the tangent map changes more, as the proof does |
| the bounds are too wide at that size, and the cell lies inside the Face | tells the Face as folded: what is left of a radius of curvature there is no radius of a Surface |
| the bounds are too wide at that size, and a Curve of a Loop crosses the cell | nothing: nearer to the boundary than the check resolves |

A Face that lies wholly beyond a centre of curvature has no fold in it, but every normal is turned over. The check tells it as well, with its first look.

**A round is asked of the Face.** The round of the radius r ± d is compared with the distance by the radius of its balls and by the offsets of its supports. Between its contact curves it still folds where its band no longer moves forward along the path of the centres; for a constant radius where that path bends more tightly than the new radius, 1 − (r + d)·κ·cos θ ≤ 0, κ the curvature of the path and θ the angle between the radius and its principal normal. That is the condition under which a fillet of the radius r + d is refused as `TooBig` (`band_folds`). For the offset it decides only where the Face lies: a hole or a mitre may have taken the place out of it. The offset knows a region of the parameter plane, not the Face, so the skin asks the Faces it built (`Skin::folded`, the fold check of the analysis, [hollow.md](hollow.md#validity-of-the-offset)). Measured on the joint of a spout and a belly rounded with 16: along the crotch the round keeps a radius of curvature of 0.198 towards the inside (the least over its Face, by its second derivatives over a grid of 4000 × 80 places refined around the least), so that its offset inward by 0.19 holds and by 0.2 or 2 folds. A fillet of 16.20 builds at this joint and one of 16.25 is refused as `TooBig`.

### Fourth derivatives

`SurfaceEval::fourth_derivatives(u, v)` gives the five partial derivatives of fourth order at a point, or nothing where the type does not have them in closed form. It is the counterpart of `Curve::fourth_derivative` and has two consumers: the third derivative of an offset surface, and the fourth derivative of a curve drawn on the surface (`SurfaceDerivatives::fourth_along_curve`), from which a loft or an extrusion over such a curve has its own.

A wall that carries no offset surface gets a fit, and a fit cannot follow every offset. The skin runs a wall on straight beyond its Face. The offset of an arc of radius r by d has 1 − d / r times the speed of the arc, that of the straight part the full speed, so the speed jumps at the end of the arc. A spline with simple knots follows a jump of the speed only over spans as short as the accuracy divided by the jump, about 10⁻⁶ mm, and an intersection traced across such spans ends in them. The walls of a pad or a pocket drawn on a cylinder were of this kind (arcs of radius 2 on a cylinder of radius 20, moved by 0.59 mm: 193 spans, the shortest 10⁻⁶ of the parameter). With the fourth derivative of the drawn curve in closed form they carry the exact offset, whose joint is known to the intersection.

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

### Paths on an offset

For the offset O = S + d n the basis of the tangent plane can be taken from S everywhere the offset is regular. Integrate the coordinates a of the tangent T = S′ a in this basis. The parameter velocity δ solves O′ δ = T. Differentiating T along the path gives S′ a′ + S″(a, δ). Its tangential component must be k n × T, where k is the prescribed geodesic curvature. Subtract the tangent part of the mixed derivative and solve in the basis of S to get a′. The Gaussian curvature driving the spread is K(S) / ((1 − d κ₁)(1 − d κ₂)). Verify that the offset clears both focal distances before applying this formula.

For a Surface carrying its own basis, a = δ and these are the ordinary equations. An offset needs derivatives of S only through second order. Each step takes the same six new evaluations as the ordinary calculation. The position error is measured using O′ and the tangent error using S′. The slope holds one additional table of first derivatives, with no allocation. Compare endpoints, directions and spread with direct integration on O for both signs of the displacement and curvature.

At a jump in O′ the velocity δ can change by a finite amount. A trial crossing the jump can have an error proportional to its length even as it shrinks. Use such a trial to bound the cell of the next attempt on its starting side. Only an accepted step can reach the jump and transfer the direction across it. The corner of the step and the direction on the far side still use the same one-sided evaluations as an ordinary path.

### Kinks

Where the base is only C1 (at the line where a loft passes into its straight ray, at the joint of two sections of a loft), its curvature jumps and with it the first derivatives of the offset: O is only G1 there, a kink in the parameters, none in space (`singularities` reports the line as a joint of order 1). Surface and normal are continuous, the velocity S_u and with it every quantity from first derivatives jumps.

Whether a line is a kink follows from the order the base reports for it. The loft reports per section the joints with their exact order: those of the curve (`Curve::joints`, line, circle and ellipse none), the ends of a cubic map with C2 (its extension joins with C2 there) and the ends of a straight ray with C1. So at the end of a naturally extended loft there is no kink of its offset. Before, it reported every boundary of the spans as a C1 joint across the board; at places without a jump, intersections (directions of a crossing per side) then computed with noise instead of a quantity (library 00475432, Boolean NotConverged).

**Principle.** *What runs smoothly across a kink in space runs kinked in the parameters: every algorithm that presupposes first derivatives there splits at the line and computes on each side with its own derivatives. The lines of a region are delivered by one place (`Surface::joints_in`, including those at the boundary of the region), the sides of a line by a second (`Singularity::sides`).*

| Where | what happens at a kink |
|---|---|
| geodesic and path (`Surface::path`) | no step runs across the line: one ends at it, all its stages evaluated on its side; the next starts beyond it with the rate of the same direction in space. A path that starts on the line starts on the side into which it runs |
| fit of a curve in parameter space (`Surface::fit_pcurve`) | a break where the curve crosses the line, and one before and after it at a chord of twice `FIT_ACCURACY` in space, each by the speed on its side, so that the fit, which leaves out a break that bounds a piece within its accuracy, keeps them |
| offset of a curve on the surface (`Offsets`) | tangent, velocity and curvature from the curve in space where it is known (`offsets_along`, the lane of an edge) |
| area and mass (sides of the triangulation) | a gap between chord and curve is integrated in cells between the lines, the sum of the cells at once; the strips break where the chord or the curve crosses a line. This holds for the joints of every order, not only the kinks: across the joint of the second order at a knot of the base the derivative of the density jumps ([quadrature.md](quadrature.md#principle)) |
| crossing of two branches on a line (intersection) | the directions per pair of sides, and two nodes of the curve before and after it (see [hollow.md](hollow.md#edges-with-a-tangent-end)) |

Occasion: bug report 2026-11-25-181832. Without the rule, the geodesics that move the walls for the extend ran on across the kink with the rate of the other side, and their ends were noisy by 10⁻⁴; the fit of the moved edge did not reach its accuracy (`NotConverged`), after that the measurement of the area.

### Sampling a Loft

When the offset needs a fit, each grid row has a single section parameter u. Cache the section points and derivatives at that u and combine them with the weights at each v in the same order as individual evaluation. At a node take the pure u derivatives from the section itself. A change of u, even below parameter resolution, starts a new row. The fit keeps one array of four vectors per section and still checks curvature at every sample.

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

For P rectangle pairs the normal reach proof uses O(P) work and temporary space, with about 176 bytes per tree node and two indices per pending pair. On a Surface with a piece cache, the chord bounds and tangent variation for up to 4,096 rectangles cost about 320 bytes per rectangle, or 1.3 MB of values at capacity, excluding keys and map overhead. Entries are computed on demand and live with the Surface.

## Stages

1. **The type.** `OffsetSurface` in `pm-geometry`, the variant `Surface::Offset`, every place of the kernel that distinguishes by the kinds of surfaces. The arithmetic for n and its derivatives in two variables exists once, over numbers and over ranges (like the jets in one variable). `fourth_derivatives` for sweep and extrusion.
2. **The rule.** `offset` gives the offset surface according to the table; the skin takes it unchanged (displacement 0, deviation 0). The analytic forms and the offset surface are tested against the fit. The part tests with offset free-form surfaces are approved anew after volume and area have been checked against the old values within the deviation of the fit.
3. **Fourth derivatives of the remaining types:** NURBS, loft, guided loft, blend; after that the analytic types and `Curve::Surface`. Every type that gets them thereby moves from the last row of the table to the second-to-last.
4. **STEP.** The offset surface is written as `OFFSET_SURFACE` over its base where the base is written exactly (NURBS, extrusion), and read; otherwise like every procedural type as a fit.

## Open

1. **The offset surface against its base.** Locally a surface never intersects its offset. The intersection does not know this and proves it by subdivision until the boxes separate. The relation belongs on the surface (`Surface::constructed_contacts` of the SSI plan, section 8.7), as soon as it is built there.
2. **Fourth bound and enclosures of the offset surface.** They would need those of the base up to fifth order. The approximation does not need them since it takes the base and n each to its own degree (see [Approximation](#approximation)); the proof of a curve piece on an offset surface has only the bounds of the lengths.
3. **Circular blend surface as the base of an offset surface.** Tried on 11-26: the blend surface has the fourth derivatives from the quintic pieces of its fit; with them it would carry an offset surface. But the Boolean B − O of the hollow of library 00463446 then no longer converged; across the knots of the fit the fourth derivative has no bound, the subdivision splits there. The round with one radius now has a closed form (table above). The straight sections of a chamfer admit a direct offset. The NURBS surface has carried an offset surface since 11-26: its fourth derivatives come from the Bézier piece that holds the point (`Patch::fourth_derivatives_at`), its bounds hold per pair of knot intervals, and across a knot the offset has a joint one order below that of the surface. In the library one part that previously failed at the fit now fails at the Boolean (00474220, `IntersectionFailed.NotConverged`): the same deficiency as with the blend, the intersection does not carry across every joint of the offset.
4. **Offset of a round with variable radius or a Curve as a support.** Built is the round with one radius between two surfaces (table above, `offset_round`): its balls keep their centers, the radius changes by the distance, and the supports are offset by just as much. It touches the offsets of its supports as exactly as the base touches its supports; against the offset points of the base it lies off by what the fits of both rounds deviate (library 00463446: at most 3.2·10⁻⁶ mm, median 4·10⁻¹⁰). Other rounds still need a fit. With variable radius the circle does not lie in the great circle of the ball, and the offset is the envelope of the balls of radius r(u) ± d, whose circle shifts. The round that runs out at one end (`BlendStart::RunOuts`) is fitted too: its new round would have to start with full radius within its range, but the edge does not lie on the offset supports, and the blend surface has no such start (reports 201929 and 204152; the hollow of 201929 needs 0.26 s). Such a fit costs seconds for large faces (report 193930: 7 s for 334 spans); the start "cross section in the interior" is the next step when a part needs it.
5. **A curve at a distance across a Surface whose piece is a little longer than the accuracy of the fit.** The fit keeps a piece longer than its accuracy as a span of its own (`Nurbs::fit`); where it is only a little longer and the spans beside it are long and still coarse, the least-squares spline can be irregular in it round after round, and `Offsets::curve` fails with `NotConverged`. Measured on offsets of ellipses across a torus whose range ends beside a quarter: at spreads of 7 to 61 the offset pieces of 1.0e-6 to 2.4e-6 mm failed, at a spread of 97 those up to 2.9e-6 mm; the other curves measured, with smaller spreads on the torus or on a sphere, did not fail. They failed there before the fit left out the breaks of shorter pieces as well.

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

### Guided Loft measurements

The [ending Face regression](../kernel/parts/bugs/edit-an-end-of-a-shelled-guided-loft.test.toml) with the final Edit Face suppressed measures Hollow alone. The table measures the change to the local regularity proof in the optimized native test profile, before the normal reach proof was added. Times are medians of five alternating runs of `pm-testing phases` on one logical CPU. Instructions count the entire command, including the preceding Loft. Wall times vary with machine load.

| Inside distance | Hollow before | Hollow after | Instructions before | Instructions after |
|---|---:|---:|---:|---:|
| 1 mm | 359 ms | 313 ms | 3.55 G | 3.26 G |
| 2 mm | 345 ms | 330 ms | 3.33 G | 2.87 G |
| 4 mm | 342 ms | 177 ms | 3.30 G | 1.79 G |
| 6 mm | 360 ms | 162 ms | 3.61 G | 1.68 G |
| 8 mm | 435 ms | 178 ms | 4.01 G | 1.73 G |
| 9 mm | 436 ms | 181 ms | 4.29 G | 1.83 G |

At 8 mm, `SkinFaces` falls from 126 to 18 ms. Subdivision pairs in the intersection searches fall from 10,196 to 96. The eight remaining Face intersections at the openings take 96 ms combined. At 1 and 2 mm, two additional pairs still require full intersection searches. The 10, 12 and 14 mm requests still fail at the curvature limit.

Five consecutive previews at 2, 4, 6, 8 and 9 mm shared the four underlying Guided Loft Surfaces. No regularity rectangle on a given Surface recurred at a different thickness. The needed regions change with the inset. A cache of regularity bounds keyed by exact rectangles would therefore miss across these requests.

### Thin wall previews

The [thin wall regression](../kernel/parts/hollow/a-thin-wall-on-a-guided-loft.test.toml) opens both ends of the same guided Loft. For each native server build, open the Loft before Shell once and preview inside distances 1 through 10 mm in order, then 0.1 and 0.01 mm. Repeat that sequence five times in the same session. The table gives median server times including tessellation and reply construction, with chord tolerance 0.0625 mm and angle 0.2 rad. The two development builds measure the combined effect of normal reach, tighter separating intervals and parallel wall checks. The optimized test build measures the same changes at optimization level 3.

| Wall | Development before | Development after | Optimized after | Intersection pairs before | Intersection pairs after |
|---|---:|---:|---:|---:|---:|
| 0.01 mm | Failed in 1,024 ms | 382 ms | 230 ms | Search limit reached | 56 |
| 0.1 mm | 1,265 ms | 235 ms | 142 ms | 156,184 | 66 |
| 1 mm | 454 ms | 218 ms | 125 ms | 15,732 | 72 |
| 2 mm | 407 ms | 182 ms | 109 ms | 11,036 | 70 |
| 8 mm | 269 ms | 179 ms | 110 ms | 96 | 96 |

The pair counts are the `SubdivisionPairs` counter in the full intersection searches. The separation proofs have their own bounded work. At 0.01 mm the original search exhausted its budget between opposing walls. The eight remaining Face intersections are at the two openings. Every previously successful distance in the sequence produced the same mesh bytes. At 10 mm the curvature check still rejects the offset.

## Decisions

- **A type of its own instead of a better fit.** A fit of higher degree or with fewer knots would remain a second representation of the same surface with a deviation that goes into every edge. The offset surface is exact and its costs do not depend on an accuracy.
- **Contract up to the third derivative for the offset surface too.** A fillet on a wall of a hollow needs the third derivatives of its support (`SupportPoint::bent`); a type that delivers only two would need a case distinction at every such consumer.
- **The fit stays the general case.** It is the reference against which every exact row is tested, and carries the tower over curves on offset surfaces.
- **Measuring along the section radii** (2026-11-26, bug report 193930 "Shell 1 is too slow"). Until then the new round was measured against S + d·n with the normal of the fit and replaced by the fit at more than the linear resolution. At a wall thickness of 22 mm the round of radius 28 between a plane and a torus thus lay 1.45·10⁻⁵ mm "off", although its exact cross sections are those of the base (centers to 2·10⁻⁹, directions to 4·10⁻¹¹): what was measured was the noise of the normals, and the hollow fitted for 7 s. At that stage the offset was taken along the radius of the exact cross section (deviation there 9.9·10⁻⁷ mm, the two fits; over all part tests 7.9·10⁻⁷ to 9.9·10⁻⁷), and the offset failed if the new round missed those points. Hollow of the report 7.17 s → 0.06 s; the 197 parts with `shell(` among 5,000 of the library deliver the same results.
- **The approximation as the sum of those of the base and of n** (2026-12-15, signed off on the user's instruction to decide alone). The Hollow of the lofted grips of the compatibility corpus (`shell-lofted-grip`, `js-handle-cover`, four more that go on to later features) proves that a loft and its offset 2.2 mm inward do not meet, by subdivision. It ended at the limit of 65,536 pairs of nodes: 358,939 pairs were needed. Two causes, both looseness of enclosures, not a missing relation: the bounds of the higher derivatives of the loft summed the magnitudes of all sections (10 to 200 times what the derivatives are, since what the sections share does not cancel), and the offset had no patch across the dense joints of the sections. With the loft bounds by ranges summed about one section within each piece of the weights (`LoftSurface::relative_derivative_bounds`) the pairs fell to 82,223, with the approximation as the sum to 31,243; the Hollow of the grip takes 5 s, its volume equals that of the earlier kernel to 10⁻⁶. The approximation of O itself as the better of its own Taylor patch and the sum was measured too and gave the same counts: the sum is at least as tight wherever both exist. The relation of a surface and its offset (open point 1) would end the search without subdivision; it is not needed for convergence now and stays open.
- **The round is rebuilt, not scaled and not carried as an offset surface over the fit** (2026-11-26). The offset surface over the blend surface was tried (open point 3) and failed at the knots of the fit. The round between the offset supports is an ordinary blend surface with its own definition: everything the kernel knows about blend surfaces (cross sections, contact curves, the path "Sections" of the intersection) holds for it unchanged, because it really touches its supports. Measured: hollow of library 00463446 18.1 s → 0.75 s (two fits of 3 s each and the intersections with the fitted surfaces drop out), thicken of report 173931 4.0 → 1.5 s; the 445 parts of the library with `shell(` together 389 → 305 s with the same results.
