# Variable fillet: courses of the cross section along the chain

Status: draft, not signed off.

This document specifies the variable fillet and the rule it rests on: every value of a cross section (the radius, the rho of a conic, the width of a chord-width fillet, the offsets of a chamfer, the shape of a curvature-continuous section) may be a course along the chain, and the cross section at a place is the cross section of the constant blend with the values at that place. The full round ([fillet-full-round.md](fillet-full-round.md)) and the profiles "curvature continuous" and "chord width" ([fillet-profiles.md](fillet-profiles.md)) build on the same rule. The rules for the band, its ends, joints, runouts and corners are those of the bottom-up construction, the chain end design, the blend joint design, the run-out design and the vertex blend design. This document says which inputs of those rules a course changes. It changes none of the rules.

## Goal

**Old files.** The earlier application has the fillet type "Variable radius" (`filletType: "variable"`). It takes one picked edge and a start and an end radius (`radii: [r0, r1]`, both > 0). The radius runs linearly by arc length along the edge, starting at the end nearer the pick point, and holds the end values on the edges that tangent propagation adds. With a conic profile each end may have its own rho (`rhos`). With the chord-width profile the two values are widths. With the curvature-continuous profile `shape` and `g3` stay constant. Its hint says "Straight edges between planar faces", but the code took any edge whose faces meet at an angle between 10⁻³ rad and π − 10⁻³ rad. The corpus of old files has 4 variable fillets, e.g. `part-232153` F22 with `radii: [1, 4.1]` and `fillet-beside-a-large-chamfer-closed-192536` F60 with `radii: [6, 1]`. The translator rejects them today (`TranslationError::Unsupported`).

**Kernel today.**
- pm-geometry knows courses: `Law::Constant`, `Law::Linear` over the fraction of the arc length, and `Law::Part`. `BlendSection` carries them, but the fillet feature passes only constant radii.
- In the exact construction for two planes, a `Law::Linear` with an inner sample fails with `NoSection` where its slope jumps.
- The procedural surface (`BlendSurface`) defines the cross section of a varying radius as the envelope of the balls, which depends on the rate of the radius (see Principle 3).
- What else does not hold is listed under "Found in the kernel".

**Goal.** One rule for a value of a cross section that varies along the chain:
- It works on every support and every chain the constant fillet takes.
- The old variable fillet follows from it as one case.
- A constant course is today's blend and folds where today's blend folds.

## Principle

### 1. A cross section is a ball and a curve

Every fillet profile is a ball and a curve between the ball's contacts with the supports. The profiles differ in what fixes the ball and in what the curve is:

| Profile | The ball at a place | The curve between the contacts | Document |
|---|---|---|---|
| circular | radius r given | the arc of the ball (Principle 3) | this one |
| conic | radius r given | the rational quadratic through the contacts with rho, tangent to the supports | [conic-fillet.md](../conic-fillet.md) |
| curvature continuous | radius r·q(shape) given | two transitions and a middle arc, G2 (G3) to the supports | [fillet-profiles.md](fillet-profiles.md) |
| chord width | solved: its contacts lie w apart | the arc of the ball | [fillet-profiles.md](fillet-profiles.md) |
| full round | solved: it touches a third support | the arc of the ball through the three contacts | [fillet-full-round.md](fillet-full-round.md) |
| chamfer (for comparison) | none: two offsets | the line between the contacts | the chamfer proposal |

The values a user gives (r, w, rho, shape, offsets) are the **values of the section**. Each of them may be a course.

### 2. A course is a value at every place of the chain

A **place** is a point of an edge of the chain. The **ball at a place** is the ball of the constant fillet with the values at that place: its centre lies in the plane across the edge at that point (the station plane of today's constant blend), and it touches both supports. A **course** gives each value at every place:

- **Control places** carry given values. A control place is either a vertex of an edge of the chain (the set's edges and those propagation adds), or a place inside such an edge at a fraction q (0 < q < 1) of its arc length, measured from one of its vertices. On a ring edge, which has no vertex, q is measured from the point where the edge's parameter starts.
- **Between two control places that follow each other along the chain**, the value is interpolated by arc length along the chain's edges.
  - *Straight* is linear.
  - *Smooth* is the cubic spline through all control places of the chain that is C2 at each of them and has slope zero at the outermost ones; on a closed chain it is periodic.
- **Beyond the outermost control places** the value is held. This covers the edges that tangent propagation adds, and the band where it continues beyond the end of the chain toward a cap or a mitre.
- A chain without a control place has the set's value everywhere: a constant course. A chain with one control place has that value everywhere.

Places are topological: a vertex, or an edge with a fraction from a named vertex. A course therefore depends neither on the direction of an edge or of the chain nor on the parametrisation of a curve. The value at a place follows from the place's arc length along the chain, which phase A knows once it has formed the chain.

A vertex without a value is a place like any other: its value is interpolated or held. Such vertices are the inner vertices of a tangent chain, the ends of propagated edges, and a vertex that an earlier feature put on a picked edge. So a course over a tangent chain of a line, an arc and a line, with values only at its two ends, varies over the whole chain, as the user expects.

The decisions that form the chain (`continues` and `meet_at_the_cross_section` in phase A) are taken before the chain and its course exist. As today, they use the largest size of the set's cross section as the lever that turns an angle into a distance: `BlendSection::max_size`, which `Chosen.radius` holds, and for a course that is the largest of the set's value and its control values. For a straight course this is the largest radius of any ball of the set. A link it admits therefore moves the cross sections apart by no more than the tolerance, and the decision does not depend on the course it precedes.

### 3. The cross section at a place depends on the values there, not on their rates

**The cross section at a place is the cross section of the constant blend with the values at that place:** the ball of the place, its contacts, and the curve of the profile between them.

For the circle this is the arc of the one circle on the ball that passes through all its contacts and whose plane passes nearest to the centre:
- With two contacts A and B it is the great circle through them, in the plane of the centre and the contacts.
- With three contacts (the full round) it is the one circle through them.

Why this rule:

1. **The contacts lie on the circle of the envelope, so the band is tangent to its supports.** Take a family of balls (centre M(s), radius r(s)) that touch a support at A(s). The point A(s) lies on the support, so for every s′ near s it lies outside the ball at s′ or on it, and it lies on the ball at s′ = s. The function |A(s) − M(s′)|² − r(s′)² therefore has a minimum at s′ = s, and its derivative by s′ vanishes there: A(s) lies on the characteristic circle of the family. On that circle the surface through the arcs is tangent to the ball, and the ball is tangent to the support. So the band is G1 to its supports for every course, as the constant fillet is.
2. **The cross section depends only on values, so two pieces with the same values at a place share their cross section there.** Where a course kinks, both pieces end in the same arc. The band is closed there without a rule of its own (Principle 4), and the joint rule of the blend joint design applies as written.
3. **Everything that asks for the cross section of the ball at a place gets the cross section of a constant blend.** This covers the cap points, the walls, the mitres, the runout and the corners, so their rules hold unchanged (section "How the signed-off rules take a course").
4. **A constant course is today's blend.** For a constant radius the characteristic circle is the great circle through the contacts. It folds where today's blend folds, and every existing part test keeps its result.
5. **The old files built exactly this.** The earlier application laid its sections in the plane of the centre and the contacts, with the centre in the plane across the edge.

**Limit.** Inside the band the surface is tangent to the ball only at the contacts. Suppose the chain joins G1 with a jump of curvature, e.g. a line and an arc, and the course is not stationary there. Then the two pieces share the arc, but inside the band their tangent planes differ by an angle of the order r·|dr/ds|·Δκ. Whether the edge between the two faces is smooth or creased is measured (Principle 4). The envelope (see "Rejected") has a gap there instead.

### 4. Where a course is not smooth, the band is split

The band is one surface wherever the course is C1 (its slope continuous) and the chain is one edge. There the fit of the surface, C2 within the tolerance, represents it.

Where the slope of a course jumps, the band is split at that place. This happens at a control place of a straight course whose two neighbouring pieces have different slopes, and at the outermost control place of a straight course, where the held part begins. The split works as follows:
- The edge of the chain gets a vertex at the place, as phase A already splits an edge at a runout (`split_at`).
- The two pieces meet in a joint with their common cross section.
- Whether the edge between the two faces is smooth is measured as for every new edge: the angle between the face normals along it against the angular resolution.

A smooth course is C2 at its inner control places and C1 at its outermost ones, so a course never splits it.

### 5. What asks for the radius asks the ball at its place

Every construction after the chain is formed that today takes "the radius" of a chain takes the value of the course at the place of its ball:
- the cap points P: the ball at the end place, held beyond it;
- the points X and Y of a mitre: the ball of each blend at the place where it touches the other's support;
- the gap of a joint: the opening times the radius at the vertex;
- `smooth_for_ball`: the opening times the radius at the place;
- the sphere corner: one ball that is the ball of every blend at its place.

Where the place itself depends on the point sought (X, Y), the place is an unknown of the solve: the ball of the blend at place s touches the third surface, one equation in s.

### 6. The values have ranges

- **Radius and chord width** are at least 0. Where a course is 0 the band closes in a point: the contact curves meet the edge there (the run-out design).
- **Rho** lies in (0, 1); **shape** in [0.1, 1].
- **Who checks.** A straight course lies between its control values, so the feature checks the control values. A smooth course can overshoot, so phase A checks the minimum and the maximum of each cubic piece against the range once the chain is formed (closed form: the roots of the piece's derivative).

## How the signed-off rules take a course

| Rule | Where | What a course changes | What follows unchanged |
|---|---|---|---|
| The band is closed before it is sewn: the walk of the rim, the wall, the sections, the side rule | the bottom-up construction | nothing: the walk asks the band for its contact curves and cross sections, and the course gives them | the whole rule |
| Chain end: the wall, the cap points P, the turns Q, the cross section as the wall where no Face ends the Edge | the chain end design, the bottom-up construction | the ball beyond the end is the held ball; `cap_points` takes the offsets of the section at the end place instead of `constant_offsets()` | `LiftedCurve::first_reaching` with a constant lift; the rule |
| Joint: common cross section; the gap is the opening times the radius against the largest local tolerance | the blend joint design | the radius is the value at the vertex; a kink of a course is a joint at a new vertex (Principle 4) | the rule and Proposal G (joint or mitre) |
| Minimum size of a part (Proposal M) | the blend joint design | a control place that is not certainly farther than the minimum size from a vertex or from another control place is that vertex or place; two different values there are an error | the rule |
| Runout | the run-out design | a course that is 0 at a place makes the contact curves meet the edge there; `TooSmall` is raised only where no part of the band along the edge is certainly wider than the minimum size | rows 1 to 13 |
| Several blends at one vertex: X, Y, P, mitres | the bottom-up construction | X and Y are solved with the ball at its place, with the place as an unknown where the course varies | the mitres and the free choice among them |
| Sphere corner: three or more blends of one convexity and one constant radius | the bottom-up construction | "one constant radius" becomes "one ball that is every blend's ball at its place"; for constant courses this is the same | the rule; a corner of different balls stays `Unsupported.Vertex` until the vertex blend design is built |
| Overflow: cliff edge, notch, `KeepEdge`, `KeepSurface` | the bottom-up construction, the blend joint design | the ball that rolls along a cliff edge has the radius of its place | the table of overflows |
| `ChainConflict`: tangent edges of different sets | `links` in phase A | nothing: sets with different courses conflict as sets with different radii do | as today |
| Folding: cylinder, torus, sphere, extrusion and sweep of a conic | `folded_blend` | a varying course does not fold (`NotFolded::CourseNotConstant`) | a constant course folds as today |

## Cases

The cases follow from four questions: where the control places lie, how the course runs between and beyond them, which values it takes, and what the chain does there.

| No. | Case | Consequence of the rule | Result |
|---|---|---|---|
| 1 | no control place | constant course, the set's value | today's fillet, folded where today's is |
| 2 | control places, all values equal | constant course | as 1; the special case "constant" is tested against it |
| 3 | one control place | constant course, that value | as 1 |
| 4 | two vertex values on one edge, straight (the old file) | linear between them, held beyond on propagated edges; the band splits at the two vertices if propagated edges follow | one face per edge of the chain; procedural surface |
| 5 | as 4, smooth | cubic with slope zero at both ends; G1 into the held part | one face per edge; no split by the course |
| 6 | an inner control place, straight, the slopes differ | kink: the edge gets a vertex there, joint with common cross section | two faces on that edge; the edge between them smooth or creased by measure |
| 7 | as 6, smooth | C2 through the place | one face |
| 8 | as 6, the three values on one line (slopes equal within the tolerance) | no kink | one face |
| 9 | values only at the ends of a tangent chain (line, arc, line) | interpolated over the chain; the inner vertices are places | one face per edge; at the joint line/arc a crease of order r·r′·Δκ, the edge smooth or creased by measure (Principle 3, limit) |
| 10 | closed chain (a ring of tangent edges, or a ring edge) | periodic course; straight: linear around; smooth: periodic spline | no outermost place, nothing held |
| 11 | value 0 at a vertex at the end of the chain | the contact curves meet the edge at the vertex | the band ends in a point there (the run-out design, row 5) |
| 12 | value 0 at an inner control place | the contact curves meet the edge there; a runout is not a joint | two pieces, each ending in the point (row 3 or 4 there) |
| 13 | the course stays within the minimum size over a whole edge | no part of the band is a face | `TooSmall(edge)` |
| 14 | a smooth course overshoots below 0 (radius, width) or out of (0, 1) (rho) | out of range | `CourseOutOfRange` with the edge and the place |
| 15 | an open end of the chain where the course arrives with a slope (straight) | held beyond the end: the cap is that of the held ball | if the cap lies beyond the cross section of the end by more than the minimum size, the held piece there is a face of its own (open point 9) |
| 16 | two chains of one set meet at a vertex in a mitre or a corner | each chain has its own course; their values at the vertex may differ | the mitre with each ball at its place; a sphere only where the balls are one ball |
| 17 | three or more blends at a vertex, balls one ball at their places | the sphere corner | as today |
| 18 | as 17, the balls differ | no sphere | `Unsupported.Vertex` until the vertex blend design |
| 19 | a control place on an edge that is not in any chain of the set (a propagated edge with propagation switched off, a consumed edge) | the place has no chain | `ControlOffChain` |
| 20 | two control places within the minimum size of each other or of a vertex | one place (Proposal M) | equal values: one control; different values: `ControlsCoincide` |
| 21 | a tangent edge of another set continues the chain | `ChainConflict` as today | as today |
| 22 | the course varies at a cliff edge | the ball rolls along the cliff with the radius of its place | the overflow table |
| 23 | a conic with a rho course and a radius course | each value its own course over the same kind of places | the conic of [conic-fillet.md](../conic-fillet.md) at each place; no fold |
| 24 | a straight edge between two planes, straight radius course (the old domain) | the sections lie in the planes across the edge; the surface is an oblique circular cone | procedural surface; exactly an oblique cone (open point 4) |

## Feature definition

The variable fillet is not a feature of its own. A set of the fillet feature gets control places, and a constant set is a set without them. The full round is a different kind of fillet ([fillet-full-round.md](fillet-full-round.md)).

```
FilletFeature { header, kind: FilletKind, propagation, overflow }
FilletKind::Sets { sets: Vec<FilletSet>, size: SizeKind, cross_section, transition: Transition }
FilletKind::FullRound(…)
FilletSet { targets: Vec<Reference>, size: f64, controls: Vec<FilletControl> }
FilletControl { place: ControlPlace, size: Option<f64>, rho: Option<f64> }
ControlPlace::Vertex(Reference) | ControlPlace::Along { edge: Reference, from: Option<Reference>, fraction: f64 }
Transition::Straight | Transition::Smooth
```

`FilletKind`, `SizeKind` (radius or chord width) and the renaming of today's `FilletSet::radius` to `size` come from [fillet-full-round.md](fillet-full-round.md) and [fillet-profiles.md](fillet-profiles.md); with `SizeKind::Radius` every size below is a radius.

| Field | Meaning | Range, unit | Default |
|---|---|---|---|
| `FilletSet::size` | the value of a chain of the set without a control place for the size | mm, > 0 | as today |
| `FilletSet::controls` | the control places of the set, in the order the user added them | each place at most once | empty (constant) |
| `FilletControl::size` | the size there; none: the size course has no control here | mm, ≥ 0 | – |
| `FilletControl::rho` | a conic's rho there; none: the rho course has no control here (the set's rho holds where no control gives one) | (0, 1) | – |
| `ControlPlace::Vertex` | a vertex of an edge of the set, or of an edge the chain propagates to | reference to a vertex | – |
| `ControlPlace::Along::edge` | an edge of the set, or an edge the chain propagates to | reference to an edge | – |
| `ControlPlace::Along::from` | the vertex q is measured from; none only on a ring edge (from where its parameter starts) | reference to a vertex of `edge` | the first vertex of the edge when the user adds the place |
| `ControlPlace::Along::fraction` | q, the fraction of the arc length of the referenced edge from `from` | (0, 1), no unit (the UI shows %) | 0.5 |
| `FilletKind::Sets::transition` | straight or smooth between control places, for every course of the feature | – | `Straight` |

A control gives a value per parameter of the cross section. A parameter the cross section does not have (a rho on a circular section) is kept and not read, so switching the cross section back and forth keeps what the user entered.

**References and naming.**
- A `ControlPlace::Along` refers to the edge as the user picked it. If an earlier feature splits that edge, the reference resolves to several edges, and q is measured along all of them from `from`. The place does not move to one of the pieces.
- A `ControlPlace::Vertex` whose vertex is gone fails like every lost reference (`FeatureError::Reference`).
- The faces of the band keep today's names (`Blend` after the edge, `Corner` after the vertex, `End` after the edge and the vertex).
- Pieces of one edge split at a kink carry the same name. The namer distinguishes them by their neighbourhood (`Twin`), as it does for every group of same-named faces.

**Regeneration.**
- A control place on a picked edge keeps its fraction when the edge changes length.
- A vertex control keeps its value as long as the vertex resolves.
- Edges that propagation adds lie beyond the outermost control places unless the user put a control place on them.

**Parameters.** `FeatureParameter::ControlSize(set, control)` and `ControlRho(set, control)` are the values of a control, and `ControlFraction(set, control)` its fraction. The drag handle of the size at a control place has the geometry of today's `Radius(set)` handle (`Size(set)` after the renaming) at that place.

## Algorithm

### Steps

1. **Feature: values.**
   - The set's size is > 0, as today (`LengthNotPositive`).
   - Each control has at least one value (`ControlWithoutValue`).
   - A size value is ≥ 0 (`LengthNegative`), a rho lies in (0, 1) (`ConicShapeOutOfRange`), a fraction lies in (0, 1) (`ControlFractionOutOfRange`).
   - No two controls of a set name the same place (`ControlsCoincide`).
2. **Feature: references.**
   - The targets resolve as today (`resolve_target`).
   - A vertex control resolves to a `VertexId`.
   - An `Along` control resolves to the path of edges its reference became, ordered from `from`, and to the `VertexId` of `from`.
   - The feature hands each set to the operation as today's `BlendChainSpec`, with the courses of its values (`SectionCourses`, below) and the transition.
3. **Phase A: chains.** The chains are formed as today. The lever of `continues` and `meet_at_the_cross_section` is the largest size of the spec's section, now the largest of its value and its control values (Principle 2).
4. **Phase A: courses.** Per chain and value:
   - The control places of the spec that lie on the chain are mapped to their arc length along it (`Chain::place_of`).
   - Places within the minimum size of each other or of a vertex merge, or fail with `ControlsCoincide`.
   - The course is built as a `Law` over the fraction of the chain's arc length: straight → `Law::Linear` with the held ends, smooth → `Law::Smooth`. Its range is checked (`CourseOutOfRange`).
   - A control of the spec on no chain fails with `ControlOffChain`.
5. **Phase A: splits.** At each place where a straight course kinks (Principle 4) the edge is split (`split_at`, as at a runout), so that every edge of the chain carries a C1 course.
6. **Phase A: sizes.**
   - `check` and `opening` take the ball at its place: the contact points of the sample places with the radius there.
   - A zero of the course becomes a runout place (the contacts meet the edge where r(s) brings them within the tolerance of the edge).
   - `TooSmall` is raised only where the course stays within the minimum size along the whole edge.
7. **Phase B: the blend of an edge.** `blend_of_edge` passes `Chain::section_of(world, edge)` to `edge_blend`: the course restricted to the edge's fraction of the chain and oriented with the edge. This fixes the defect "Found in the kernel" 1.
8. **Phase B: ends, mitres, corners.**
   - Where today a construction takes `constant_size()` or `constant_offsets()`, it takes the section at its place, `BlendSection::at(fraction)`: the cap points (`cap_points`), the standing corner, the ways of the rounds between, the rebuild of older rounds.
   - X and Y are solved with the place as an unknown where the course varies at them. Where the course is held there (beyond the outermost control place), this reduces to today's `MeetingPoint::at_distances`.
9. **Phase B: the surface.** A constant course folds as today. A varying one builds the procedural `BlendSurface`, whose cross section is the frozen arc (Principle 3).
10. **Phase C** is unchanged.

### New and changed functions, by crate

| Crate | Function or type | What |
|---|---|---|
| pm-geometry | `Law::Smooth(Vec<Sample>, Closure)` | new: the C2 cubic spline through the samples; `Closure::Open` with slope zero at the end samples, `Closure::Periodic` on a closed chain |
| pm-geometry | `Law` beyond its samples | changed contract: every course holds its end values beyond its samples (today `Linear` continues its first and last piece as lines) |
| pm-geometry | `Law::at`, `derivative`, `second_derivative`, `min`, `max`, `restricted` | extended to `Smooth`; `min` and `max` in closed form per piece |
| pm-geometry | `Law::reversed` | new: the course read from the other end, for an edge against the chain |
| pm-geometry | `BlendSection::at(fraction)` | new: the constant section with the values at a fraction |
| pm-geometry | `BlendSection::Conic { radius: Law, rho: Law }`, or `BallCurve::Conic { rho: Law }` after the refactor of [fillet-profiles.md](fillet-profiles.md), open point 9 | changed: rho becomes a course |
| pm-geometry | `BlendSurface` | changed: the section of a varying course is the great circle through the contacts (in the plane of the centre and the contacts); the offset r·r′/speed of the section's centre from the ball's centre is dropped; the fit's data along u keep r′ and r″ |
| pm-geometric-algorithms | `Build::radius` | unchanged: r, r′, r″ from the law (`Smooth` included) |
| pm-operations | `Course { controls: Vec<Control>, transition: Transition }`, `Control { place: ControlPlace, value: f64 }`, `ControlPlace::{Vertex(VertexId), Along { path: Vec<EdgeId>, from: Option<VertexId>, fraction: f64 }}` | new: a course in topological places, built by the feature |
| pm-operations | `SectionCourses` in `BlendChainSpec` | new: one `Course` per value of the section (size, rho, the two offsets of a chamfer); empty is constant |
| pm-operations | `Chain::place_of`, `Chain::course_law` | new: a control place as arc length along the chain; the `Law` of a course over the chain |
| pm-operations | `Chain::section_of` | changed: oriented with the edge (`Law::reversed` for an edge against the chain); measures the arc length without falling back to the parameter range |
| pm-operations | `blend_of_edge` | changed: passes `section_of` (step 7) |
| pm-operations | `cap_points`, `standing_corner`, the ways of the rounds between, `reblend` | changed: the section at their place (step 8) |
| pm-operations | `BlendError::CourseOutOfRange { edge, at, value }`, `ControlOffChain { spec, control }`, `ControlsCoincide { spec, controls }` | new |
| pm-features | `FilletSet::controls`, `FilletControl`, `ControlPlace`, `Transition`; `FeatureParameter::ControlSize`, `ControlRho`, `ControlFraction` | new (feature definition) |
| pm-features | `ParameterError::ControlWithoutValue`, `ControlFractionOutOfRange`, `ControlsCoincide`, `LengthNegative` | new |
| pm-protocol, pm-api | `FilletSet`, `FeatureFile::Fillet` | the same fields; `controls` and `transition` are not written when empty or straight, so files written before read unchanged |

Nothing new is needed in pm-numerics. The spline is a tridiagonal (periodic: cyclic tridiagonal) solve, which `linalg` has or gets as a method there.

### Tolerances

| Quantity | Kind | Comparison | `Within` |
|---|---|---|---|
| a fraction q against 0 and 1 | a given number | `compare_exact` ("a fraction as given") | – (exact) |
| the order of two places on one edge | given fractions of one edge | `compare_exact` ("fractions of one edge as given") | – |
| the distance along the chain between two control places, or between a control place and a vertex | length | `compare_with_tolerance(d, min_size, tol)` with the minimum size of the edge | one place (Proposal M): merged if the values are equal, else `ControlsCoincide` |
| constant course: largest minus smallest value of a radius or a width | length | `classify(max − min, LINEAR_RESOLUTION)` | constant: the surfaces of both readings differ by at most the tolerance; folds |
| constant course of a rho | the move of the shoulder point, rho times the distance from the middle of the contacts to P1 | `classify(Δrho · \|P1 − M\|, LINEAR_RESOLUTION)` at the largest size | constant |
| the smallest value of a course against 0 | length | `classify(min, tol)` with the tolerance of the edge | zero: the contacts meet the edge there (runout) |
| the extremes of a smooth rho course against 0 and 1 | dimensionless, measured | `compare_with_tolerance(extreme, bound, PARAMETER_RESOLUTION)` | `CourseOutOfRange`: a clean failure |
| a kink of a straight course: the middle value's distance from the line through its neighbours | length | `compare_with_tolerance(deviation, 0, LINEAR_RESOLUTION)` | no kink: the course is that line within the tolerance |
| the crease between two pieces | angle | `compare_with_tolerance(angle, 0, ANGULAR_RESOLUTION)` as for every new edge | smooth |

### Representation of the surfaces

- **A constant course** folds where today's blend folds: cylinder, torus, sphere, and extrusion or sweep of the conic.
- **A varying course** is the procedural `BlendSurface`. Per station it holds the ball's centre, the contacts and their parameters (today's 13 coordinates), and it is fitted as today in quintic pieces along u.
  - The section across is the arc of the great circle through the contacts about the ball's centre.
  - For a conic it is the conic through the contacts with the rho of the place. The procedural surface does not know the conic today (`Unsupported.Surface`, the open point of [conic-fillet.md](../conic-fillet.md)), so a varying conic fails with `Unsupported.Surface` until it does.
- **A straight course on two planes along a straight edge** gives an oblique circular cone: each section lies in the plane across the edge with a linear radius and a linearly moving centre. That surface is exactly a ruled rational surface of degree (2, 1). It is the special case of open point 4.

## Contracts

- **`Law::Smooth`.**
  - Invariant: at least two samples, strictly ascending in `at` (exactly, as `Linear`), with `at` in [0, 1]; on a periodic course the last sample is not the first again. Established by the constructor `Law::smooth`, which asserts it.
  - Postcondition: it passes through every sample, is C2 at the inner ones, has slope zero at the first and the last sample (open) or is C2 across the period (periodic), and holds its end values beyond.
- **`Law::reversed`.** Postcondition: `reversed().at(f) == at(1 − f)`.
- **`BlendSection::at(f)`.** Postcondition: a section whose courses are constant, with the values at f.
- **`Course`** (operations).
  - Invariant: no two controls at the same place; the feature establishes it (`ControlsCoincide`).
  - Precondition of `Chain::course_law`: every `Along::path` is a path of edges in order from `from`. Violated is a bug of the feature.
- **`Chain::course_law(world, course)`.**
  - Precondition: the chain is formed.
  - Postcondition: a `Law` over the chain's fraction that takes the control values at their places and holds beyond the outermost ones.
  - Errors: `ControlOffChain`, `ControlsCoincide`, `CourseOutOfRange`.
- **`Chain::section_of(world, edge)`.**
  - Precondition: `edge` belongs to the chain.
  - Postcondition: the section over the edge's own fraction from its start to its end, also for an edge against the chain.
- **The variable fillet.**
  - Postcondition: the band is G1 to its supports. At each place its cross section is that of the constant fillet with the values there, within the fit tolerance. It is split exactly at the chain's vertices and at the places where a course's slope jumps.
  - Errors: those of today's fillet, plus the parameter errors of step 1 and the `BlendError`s above.

## Costs

| Item | Constant fillet | Variable fillet |
|---|---|---|
| course per chain | none | one arc length per edge (one quadrature each); smooth: a tridiagonal solve, O(control places) |
| value at a station | O(1) | O(log control places) by bisection, O(1) with the piece the march is in; no allocation |
| section per station | the circle of the ball | the same circle; r′ and r″ from the law for the fit's data |
| surface | folded on planes, cylinders and coaxial surfaces of revolution: 0.1 to 20 ms per fillet (the fillet performance measurements) | procedural: the march and the fit, and phase C intersects a fitted surface: as for a procedural blend today, 100 ms to 1.9 s per fillet on curved supports; on planes, too, until open point 4 |
| splits | none | one vertex and one face more per kink of a straight course; one cross section per joint |
| memory per chain | one value | two numbers per control place, four coefficients per piece of a smooth course |

The variable fillet of an old file (one straight edge between planes) is therefore one to two orders of magnitude slower than the constant fillet of the same edge, as long as the oblique cone of open point 4 does not fold it.

## UI

`app/packages/ui/src/features/fillet-feature.tsx`:

- **Fillet type** (`fillet.kind`): "Constant", "Variable", "Full round". "Variable" shows the controls of each set and the transition. It does not change the definition, since a set without controls is constant. "Full round" switches to the faces of [fillet-full-round.md](fillet-full-round.md).
- **Per set, in "Variable":**
  - the targets box and the size field as today, the field labelled as the value where no control gives one;
  - a list of control places with a row per place: its label, a size field (radius or chord width), and for a conic a rho field. An empty field means the course has no control there, and its placeholder shows the value the course takes there.
  - The kernel lists the vertices of the set's chains (with propagated edges) and the user's inner places.
  - "Add point" picks an edge of the set and adds a place at 50 % from its first vertex. Its row has a percent field and a "from" switch between the edge's two vertices.
  - "Remove" deletes a control.
- **Transition**: a choice "Straight" or "Smooth".
- **Preview.**
  - Markers at every control place, with the value at the place, like the instance markers of a pattern. A click selects the row; a marker of an inner place can be dragged along its edge, and the kernel answers with the new fraction.
  - Size drag handles at the control places that have a value.
  - The kernel reports the places in `Previewed`: a new field `fillet: Option<FilletPreviewView>` with `controls: Vec<ControlMarkerView { set, control: Option<usize>, position, value }>`. `control` is none for a vertex without a value.
- **Hint**: under the list, `fillet.variableHint`.

The UI computes no position and no value: the places, their positions and the values at places without control all come from the kernel.

**i18n keys**, each in `en.ts` and `de.ts`:
- **Labels:** `fillet.kind`, `fillet.kind.constant`, `fillet.kind.variable`, `fillet.kind.fullRound`, `fillet.controls`, `fillet.control.vertex` (with `{n}`), `fillet.control.along` (with `{n}`), `fillet.control.fraction`, `fillet.control.from`, `fillet.control.rho`, `fillet.addControl`, `fillet.removeControl`, `fillet.transition`, `fillet.transition.straight`, `fillet.transition.smooth`, `fillet.variableHint`. The size field of a row takes the label of the set's size field, `fillet.radius` or `fillet.chordWidth` ([fillet-profiles.md](fillet-profiles.md)).
- **Errors:** `error.Parameter.ControlWithoutValue`, `error.Parameter.ControlFractionOutOfRange`, `error.Parameter.ControlsCoincide`, `error.Parameter.LengthNegative`, `error.Operation.Blend.CourseOutOfRange`, `error.Operation.Blend.ControlOffChain`, `error.Operation.Blend.ControlsCoincide`.

## Translation of old files

In `kernel/crates/testing/src/fwpart/solids.rs` (`Builder::fillet`), `filletType: "variable"`:

| Old field | New |
|---|---|
| `edges` | exactly one entry `{faces, at}`; it must resolve to one new edge (as the old required one hit), else `TranslationError::Unsupported` |
| `radii: [r0, r1]` | two numbers > 0, else `TranslationError::Syntax`; `r0` is the value at the start vertex, `r1` at the end vertex, as two `ControlPlace::Vertex` controls; `FilletSet::size` = `r0` (not read: the chain has controls) |
| the start vertex | the end of the old edge nearer the pick `edges[0].at`; on a tie the start of the old edge's curve. The translator needs the old law's two ends from `located` (below). Without them it compares the pick point with the new edge's two vertices: the nearer is the start, and two distances that do not differ by more than `AT_REACH` are a `TranslationError::Query` |
| `profile` | `circular`, `conic`, `chord`, `curvature` ([fillet-profiles.md](fillet-profiles.md)); default circular |
| `rhos: [a, b]` (conic) | rho values of the same two controls; absent: the constant rho `rho` (default 0.5) |
| `chord` profile | the two values are widths: a width course ([fillet-profiles.md](fillet-profiles.md)); the old converted them to radii with the angle at the edge's middle, so the results agree where the angle along the edge is constant (the old's stated domain) |
| `curvature` profile | a radius course with `shape` (default 0.5) and `g3` (default false) constant |
| `propagate` | honoured; default true, false only if the file says false. The translator ignores `propagate: false` today for every fillet ("Found in the kernel" 8) |
| `radius` | ignored: the UI's value of the constant type |
| `num` | as for every feature |
| transition | `Straight` |

With equal radii the controls carry equal values: the constant course (case 2), as the old built the constant fillet.

**From `located`.**
- `OldEdge.at` gives the located middle of the edge where `located` is present, so for the start vertex the translator reads the pick point `edges[0].at` itself.
- The locator of the earlier code base must also write the old law's two end points, as `located.law: { start: [x, y, z], end: [x, y, z] }`: the points `a` and `b` of `fw_ops::blend::Varying`.
- The translator maps each to the new edge's vertex within `AT_REACH`. A point that hits neither vertex is a `TranslationError::Query`.

## Tests

### Unit tests

- **`Law::Smooth`:**
  - it passes through its samples;
  - the first and second derivatives agree from both sides at inner samples, within the parameter resolution times the scale;
  - slope zero at the ends; periodic on a closed course;
  - `min` and `max` against dense sampling;
  - held beyond the samples;
  - `restricted` composed with `reversed`.
  The special case: a smooth course through equal values is constant and equals `Law::Constant`.
- **`Law::Linear` held beyond** its samples (changed contract).
- **`BlendSection::at`**, for every kind of section.
- **`BlendSurface` with a varying law:**
  - the section is the great circle through the contacts;
  - on two planes along a straight edge with a linear law, every section lies in the plane across the edge, and the surface lies on the oblique cone (closed form) within the fit tolerance;
  - with a constant law the surface is today's.
- **`Chain::course_law`:**
  - places mapped to arc lengths, also for an edge against the chain, a referenced edge split into two, and a ring edge;
  - held beyond the outermost place on propagated edges;
  - merge of places within the minimum size, and `ControlsCoincide` with different values;
  - `ControlOffChain`;
  - `CourseOutOfRange` for a smooth course that overshoots.
- **`Chain::section_of`** on an edge against the chain: the course reversed.
- **Splits:** a straight course with an inner kink splits the edge there; three values on a line do not.
- **Runout:** a zero at a vertex and at an inner place.
- **Feature:** the parameter errors of step 1.

### Part tests

Each part test also runs its constant counterpart as the special case where one exists.

1. **One edge of a block, r from 1 to 5, straight.**
   - Volume: the sections lie in the planes across the edge, each with the area (1 − π/4)·r², so the removed volume is (1 − π/4)·L·(r0² + r0·r1 + r1²)/3.
   - Counts: one face.
   - The variant with all values 3 equals the constant fillet of 3.
2. **As 1, smooth.** Volume (1 − π/4)·∫ r(s)² ds with the cubic.
3. **As 1 with an inner control at 50 %, straight.** Two faces; the edge between them creased (|Δr′| beyond the angular resolution).
4. **As 1 with r = 0 at one vertex.** A three-sided face that ends in the point.
5. **The top chain of a D-shaped block** (line, arc, line), values only at the two ends. One face per edge; the crease at the joints of line and arc measured and recorded.
6. **An edge whose end face is oblique, straight course.** The piece held beyond the end (case 15).
7. **Two edges of a block at a convex corner,** one set, different values at the corner: mitre and cap as today with each ball at its place.
8. **The 4 variable fillets of the old corpus.** Counts and volume.

### Comparisons (not run here)

1. **Variable fillet on a block edge, r from 1 to 10 over 30 mm, straight.** The section at 50 %: is the arc in the plane across the edge (the frozen rule), or offset along the edge by r·dr/dσ (the envelope)? Measure the distance of the arc's middle point from the edge, and of the contact lines.
2. **Straight and smooth** on the same edge: the radius at 25 %, 50 % and 75 % (the shape of the smooth transition, and whether it has slope zero at the ends).
3. **An inner control point with straight transition:** the number of faces along the edge.
4. **Radius 0 at a vertex:** whether the reference accepts it, and the face there.
5. **A tangent chain line–arc–line with values only at the ends:** whether unassigned inner vertices are interpolated, and the angle between the faces across the joints.
6. **A variable fillet ending at an oblique end face:** a separate small face beyond the end section or not.
7. **The 4 old variable fillets** rebuilt in the reference: volume and face counts.

## Found in the kernel

1. **`blend_of_edge` passes the wrong section.** It passes `chain.section_along(edge)`, the whole chain's course unrestricted, to `edge_blend` (`kernel/crates/operations/src/blend/trace.rs`), so each edge's surface would run the whole course over its own length. `Chain::section_of` restricts the course to the edge's fraction but does not reverse it for an edge that runs against the chain. Both are harmless while every course is constant.
2. **`Chain::section_of` falls back silently.** It measures an edge whose length fails by its parameter range (`unwrap_or(x.t1() - x.t0())`), and the fractions are then wrong for a curve not parametrised by arc length.
3. **`Law::Linear` continues its end pieces as lines** beyond its samples, whereas the old files, the reference and this rule hold. The `Law` documentation says the linear course is "G1 across the cross sections" at its inner samples. Under the envelope definition the measured result is a gap (`NoSection`, the exact construction for two planes); under Principle 3 it is a crease.
4. **The procedural `BlendSurface` builds the envelope for a varying law.** The tests with a growing `Law::linear` in `blended_tests.rs`, `guide_tests.rs` and `tests.rs` of `pm-geometric-algorithms` check that envelope and change with Principle 3.
5. **Phase A raises `TooSmall` from `min_size` of the whole section** (`definition.rs`), so a course that reaches 0 at a vertex would be rejected.
6. **Constructions that require a constant section** return `None` or `Unsupported` for a varying one: `trace.rs` at lines 2463, 2850, 2958, 3002, 3834, 3864 and 4948, `cap.rs` at line 269, and `reblend.rs` at lines 73 and 199.
7. **A conic's rho is a number** (`BlendSection::Conic { rho: f64 }`), not a course.
8. **The translator ignores `propagate: false`.** It always propagates (`FilletFeature::new(name, vec![set], true)` in `fwpart/solids.rs`).

## Open points

1. **Frozen section or envelope.** Recommendation: the frozen section (Principle 3). It is closed at every kink of a course, it is what the old files built, and it leaves every rule of the band unchanged. If the reference builds the envelope, the difference is of order r·r′² and decides whether old files and the reference can both be met.
2. **Vertices without a value.** Recommendation: interpolated or held (Principle 2).
3. **The lever of the chain decisions.** Recommendation: the largest control value (Principle 2), as today's `max_size`. The radius at the vertex itself would need the course, which needs the chain.
4. **The oblique cone.** Recommendation: not in the first build. Later, add it as a special case of the procedural surface for a straight course on two planes along a straight edge: a ruled rational surface of degree (2, 1), tested against the fit. It brings the old variable fillets back to the cost of a folded blend.
5. **The ends of a smooth course.** Recommendation: slope zero, so the band joins the held part G1 without a split. The natural spline (second derivative zero) would kink there.
6. **The overshoot of a smooth course.** Recommendation: `CourseOutOfRange`.
7. **Control places on a ring edge.** Recommendation: measured from where the edge's parameter starts, which is stable as long as the curve's frame is (e.g. the circle of a sketch). An angle from a named direction would be more robust, but needs a reference the feature does not have yet.
8. **Shape and the chamfer offsets as courses.** The machinery takes them unchanged. Recommendation: offer only radius (width) and rho, as the old application does, and add the others when a user needs them.
9. **The piece beyond the end of a straight course** (case 15). Recommendation: accept the extra face where the cap lies beyond the end section by more than the minimum size.
10. **The crease at a jump of curvature** (Principle 3, limit). If the reference is G1 there, revisit open point 1.

## Rejected

- **The envelope of the balls**, today's definition of `BlendSurface` for a varying law. Its section is the characteristic circle, offset from the ball's centre by r·dr/dσ along the motion of the centre. Its advantage is that the surface is tangent to the ball everywhere. But it depends on the rate of the course:
  - At a kink of a straight course the two pieces have different circles: a gap, which the measurement of `NoSection` shows.
  - At a G1 joint with a jump of curvature, dr/dσ jumps even for a course that is C1 in the edge's arc length, because the speed of the centre jumps: a gap again.
  - Where the course is held beyond an end, the last section of the band (r′ ≠ 0) differs from the section of the held ball that the cap sees (r′ = 0).
  - It differs from the old files by an amount of order r·r′².
- **A course over the fraction of the chain's arc length as the definition** (today's `Law` alone). An earlier feature that changes the length of one edge of the chain would move every place. Topological places stay where the user put them, and the `Law` is built from them per regeneration.
- **Every vertex of the set as a control place, with the set's value where none is given.** Phase A would then know every vertex value before the chain is formed. But a course over a tangent chain would fall back to the set's value at every inner vertex, against what the user expects.

## Links to add

- [README.md](../../README.md): the fillet in the feature list, variable radius, with a link here.
- [conic-fillet.md](../conic-fillet.md), "Open": rho as a course.
- The bottom-up construction, the blend sections: "the ball at its place" for a course.
- The blend joint design: a kink of a course is a joint.
- The run-out design: a zero of a course is a runout place.
- The exact construction for two planes: the envelope superseded by Principle 3.
