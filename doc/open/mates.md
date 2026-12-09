# Mates: placing components by relations

Status: draft, not signed off.

This document specifies the mates of an assembly: what each kind of mate requires of the two components it relates, how a reference becomes the element a mate works with, the one rule by which all mates of an assembly are solved together, degrees of freedom, redundant and conflicting mates, dragging, limits, the coupled (mechanical) mates, tolerances, errors, costs, the UI and the translation of the earlier application's mates. The assembly itself (components, occurrences, references through occurrences, the file) is in [assemblies.md](assemblies.md). How the code is documented is in [writing-docs.md](../writing-docs.md).

## Goal

Every mate kind of the earlier application, with the same meaning, solved by one rule that does not depend on the order of the mates: coincident, parallel, perpendicular, tangent, concentric, distance, angle, lock, symmetric, width, path, profile centre, slot, hinge, limits (minimum and maximum of a distance or an angle), gear, rack and pinion, screw, cam, linear coupler and universal joint. An assembly of the earlier application opens with every mate holding and every component where it was; a mechanism can be dragged at the speed of the pointer.

The earlier application solved a mate by moving the component of its first reference with the other side held, mate after mate in the order of the feature list, and chased the moved components round by round until all held (`mate.rs`, `chase`). The result depended on that order and on which side came first. This is not taken over.

## Principle

**The poses of the free components are the poses nearest to their stored poses at which every mate holds.**

1. **Unknowns.** Each placed (not fixed) component has an unknown rigid pose. Fixed components, the components inside rigid sub-assemblies and the assembly's base geometry are known. The poses of pattern instances and mirrored components are functions of other poses ([assemblies.md](assemblies.md)); they have no unknowns of their own, and a mate on them acts through those functions. A coupled mate adds the turn of each turning side as an unknown (its phase, below); a path or cam mate adds the foot of the contact on the path or the cam.
2. **Elements.** Each reference of a mate is reduced to an element (table below) in the coordinates of its definition, and carried into the assembly by the pose of its occurrence.
3. **Mates are equations.** A mate is a set of equations on its elements (and, for limits, inequalities). Every equation is a residual in mm: a distance directly, an angle times a lever.
4. **Nearest.** Among the poses that satisfy all equations, the solve takes the one at which the components move least: the sum over the free components of |t|² + ℓ²·|ω|², with t the translation of the centre of the component's box, ω the rotation vector of the change of pose and ℓ the component's lever (half the diagonal of its definition's box). This is the squared motion of a typical point of the component; it does not depend on the order of mates or components, and for poses that already satisfy everything it is zero: nothing moves.
5. **States.** After the solve, the analysis of the equations at the solution gives each component's degrees of freedom, the mates that are redundant (dependent on others, yet holding) and the mates in conflict (the residual no motion can remove). Redundant mates are allowed; conflicting mates leave their block of components where it was and are reported.

### Elements

| Reference | Element | Data (in the definition's coordinates) |
|---|---|---|
| Planar face; construction or base plane | plane | point, unit normal (out of the material for a face) |
| Straight edge; sketch line; axis | line | point, unit direction |
| Vertex; sketch point; origin | point | position |
| Cylindrical face | cylinder | axis (point, direction), radius r |
| Conical face | cone | axis, apex, half-angle α |
| Spherical face | sphere | centre, radius r |
| Toroidal face | torus | axis, centre, major radius R, minor radius r |
| Circular edge or arc; sketch circle or arc | circle | centre, axis direction, radius r |
| Any other face (B-spline, offset, swept, …) | surface | the face, evaluated at a foot (u, v) |
| Any other edge or curve | curve | the curve, evaluated at a foot u |

The element of a face or an edge is what `AnalysisWorld::shape` reports for it (`Shape::Plane`, `Cylinder`, `Cone`, `Sphere`, `Torus`, `Line`, `Circle`, `Vertex`, `Other`), so a B-spline face that is a plane within its tolerance is a plane, by the one recognition the kernel has.

**The core and the radius.** For tangency and for distances between round elements, each element has a core: a plane is its own core (radius 0), a cylinder's core is its axis (radius r), a sphere's its centre (r), a torus' its spine circle (r), a line and a point are their own cores (0).

**The centres.** For concentric mates: a point and a sphere have a centre point; a cylinder, a cone and a line have an axis; a circle and a torus have both, an axis and a centre point on it.

**A circle takes the form of the other side.** A circle is a plane (its plane, with its centre as the point), a line (its axis) and a point (its centre) at once. In a mate it takes the form of the element on the other side: with a plane it is its plane, with a line, a cylinder or a cone its axis, with a point or a sphere its centre, with a circle a circle. This is the earlier application's pairing (`paired`), kept as the rule, so that its mates on circular edges mean the same.

### Measures

Every equation is built from four measures, each defined once:

| Measure | Of | Definition | Unit of the residual |
|---|---|---|---|
| Distance | two elements of the case tables | the length of the common normal between them (signed for a plane, by its normal) | mm |
| Angle | two directions | atan2(\|a × b\|, a · b) ∈ [0, π] | rad × lever |
| Turn | an occurrence about an axis | the signed angle about the axis from a reference direction to a direction fixed in the occurrence, both projected across the axis (`Vec3::angle_about`); unwrapped by the phase | rad × lever |
| Travel | an occurrence along a direction | the component along the direction of the motion of a point fixed in the occurrence, relative to a reference occurrence (default: the assembly) | mm |

The lever of a directional or turning residual is the larger lever of the two occurrences of the mate: an angular error ε shows as a displacement ε·ℓ at the rim of the larger component, which is what the linear tolerance bounds.

**Phases.** A turn is known from a pose only modulo a full turn, but a gear driven by a rack that travels three turns of its pinion must turn by the ratio of three turns, not of what remains modulo one. So each turning side of a coupled mate has a phase τ: an unknown, stored with the mate, tied to the pose by the residual wrap(turn(pose) − τ) = 0 (wrap into (−π, π], exact), while the mate's own equation relates phases linearly. Windings accumulate across solves; the earlier application retook its turns at every regeneration within half a turn, which agrees with this wherever a single solve turns a side by less than half a turn.

### Alignment and side

Where a mate relates two directions that may point the same way or opposite ways, the mate stores which (`Aligned`, `AntiAligned`). It is chosen when the mate is created, as the directions lie at the stored poses: `side_within(a, b, lever, LINEAR_RESOLUTION)` → `Greater` aligned, `Less` anti-aligned, `Within` (perpendicular at creation: neither is nearer) the default of the kind: anti-aligned for two planar faces of a coincident, distance or tangent mate (faces touch face to face), aligned otherwise. The page has a flip. A signed distance to a plane likewise stores its side, chosen as the side on which the element lies at creation (`Within`: the positive side).

### Cases: the standard mates

Rows are the number of independent scalar equations; a pair not in a table is refused with `Mate.Unsupported { kind, a, b }` (the two element kinds). Pairs are unordered.

**Coincident**: the lower-dimensional element lies in the other; elements of the same dimension coincide.

| Pair | Holds when | Rows |
|---|---|---|
| point, point | the points coincide | 3 |
| point, line | the point lies on the line | 2 |
| point, plane | the point lies in the plane | 1 |
| point, cylinder / sphere | the point lies at r from the core | 1 |
| point, cone | the point lies on the cone (its distance to the axis is its height above the apex times tan α) | 1 |
| point, torus | the point lies at r from the spine circle | 1 |
| point, surface | the point is S(u, v), the foot an unknown | 3 (2 unknowns) |
| point, curve | the point is C(u), the foot an unknown | 3 (1 unknown) |
| line, line | the lines coincide | 4 |
| line, plane | the line lies in the plane | 2 |
| line, cylinder | the line is a ruling: parallel to the axis at r | 3 |
| line, cone | the line is a ruling: through the apex at α to the axis | 3 |
| plane, plane | the planes coincide (alignment: anti-aligned for two faces) | 3 |
| circle, circle | the circles coincide: their planes coincide and their centres | 5 |
| cylinder, cylinder; sphere, sphere; cone, cone | the surfaces coincide: same axis (same centre; same apex and axis) | 4; 3; 5 |

A pair of round elements whose radii (or half-angles) differ beyond the sum of their tolerances cannot coincide: `Mate.RadiiDiffer { mate, ra, rb }`, decided by `compare_with_tolerance(ra, rb, tol_a + tol_b)` with `Within` coinciding.

**Concentric**: the centres coincide, by the richest kind of centre both have: two axes coincide (4 rows); where one has only a centre point (a point, a sphere), it coincides with the other's centre point if the other has one (circle, torus, sphere, point; 3 rows), and lies on its axis otherwise (cylinder, cone, line; 2 rows). Planes and other surfaces have no centre: `Unsupported`.

**Distance d** (d ≥ 0 mm): the distance between the elements (between their cores for cylinders, spheres and circles taken by their centre or axis) is d.

| Pair | Holds when | Rows |
|---|---|---|
| point, point | \|p − q\| = d | 1 |
| point, line | the distance to the line is d | 1 |
| point, plane | the signed distance is side · d | 1 |
| line, line | parallel (alignment) at d | 3 |
| line, plane | parallel to the plane at side · d | 2 |
| plane, plane | parallel (alignment) at side · d | 3 |

Where the distance is a norm (point–point, point–line, line–line), d = 0 is the coincidence of the elements, whose level set has more rows than the distance's (the norm is not differentiable there): `compare_with_tolerance(d, 0, LINEAR_RESOLUTION)` → `Within` gives the rows of coincident. This follows from the geometry: a distance of 0 between two points fixes three coordinates, not one. A signed distance to a plane has no such case.

**Parallel**: the directions are parallel, with alignment (2 rows); for a line and a plane, the line is perpendicular to the normal (1 row).

**Perpendicular**: two directions of the same kind (plane–plane, line–line) are perpendicular (1 row); a line and a plane: the line is parallel to the normal, with alignment (2 rows).

**Angle θ** (θ ∈ [0, π] rad): the angle between the directions (the second reversed when anti-aligned) is θ (1 row); for a line and a plane, the angle between the line and the plane, π/2 minus its angle to the normal. θ within `ANGULAR_RESOLUTION` of 0 or π is parallel (2 rows), by the same geometry as a distance of 0; θ = π/2 is not special (perpendicular has 1 row, as the angle has).

**Tangent**: the surfaces touch; their cores lie at r_a + r_b (outside) or \|r_a − r_b\| (inside; stored like the alignment, chosen at creation as the elements lie), and they touch along the largest set their kinds allow.

| Pair | Holds when | Rows |
|---|---|---|
| plane, cylinder | the axis is parallel to the plane at side · r | 2 |
| plane, sphere | the centre at side · r | 1 |
| plane, cone | the plane contains a ruling: the axis at π/2 − α to the normal, the apex in the plane | 2 |
| plane, torus | the torus lies flat: the axis along the normal, the centre at side · r | 3 |
| cylinder, cylinder | parallel axes at the core distance | 3 |
| cylinder, sphere; sphere, sphere | the centre at the core distance from the axis; from the centre | 1 |
| line, cylinder | as coincident line, cylinder | 3 |
| surface, any | a cam (below) | — |

**Lock**: the relative pose of the two occurrences is the one stored when the mate was created (6 rows: the translation and the rotation vector of P_b⁻¹ ∘ P_a ∘ L⁻¹, the rotation times the lever).

### Cases: the advanced mates

**Symmetric** (A, B and a plane Π of any occurrence or a base plane): B coincides with the mirror image of A in Π, by the coincident table applied to (mirror(A), B), with alignment between the mirrored direction of A and that of B. Round elements must have equal radii (`RadiiDiffer`).

**Width** (tab A and optionally A2, groove B and B2): the tab is centred in the groove. The groove's mid-plane is the plane of the points equidistant from B and B2 between them: with the normals n, n₂ of the groove's faces (out of the material, into the gap), its normal is n − n₂ and it satisfies (n − n₂) · x = n · p − n₂ · p₂. One formula for parallel faces (the plane half-way) and for faces at an angle (the bisector); faces facing the same way (n − n₂ = 0 within `LINEAR_RESOLUTION` over the lever) are no groove: `Mate.NotAGroove`. The tab: two planar faces give their mid-plane by the same formula, which coincides with the groove's (3 rows); one cylindrical face gives its axis, which lies in the groove's mid-plane (2 rows).

**Profile centre** (A, B: planar faces or circular edges): the centre of A's profile lies on the normal through the centre of B's profile at the offset (mm), the planes parallel with alignment (default anti-aligned: the faces face each other). The centre of a planar face's profile is the area centroid of the region its outer loop bounds; of a circular edge, its centre. 5 rows. Locking the rotation is open point 3.

**Path** (a point of A: vertex, sketch point or circle centre; a path of B: a chain of edges or sketch curves, open or closed): the point lies on the path at a foot (piece and parameter, an unknown; 3 rows). When the foot leaves its piece (`Range::holds` gives `Before` or `Beyond`), it continues on the neighbouring piece of the chain at the shared end; at the ends of an open chain the foot stays on the chain (an inequality, as a limit). Modes: free; a distance along the path from its start (mm) or a percentage of its length (1 more row). Pitch and yaw control is open point 3.

**Linear coupler** (lines A and B, each with a reference occurrence, by default the assembly): the travels relate as Δs_B = q · Δs_A, q ≠ 0 (1 row; the travels at the stored poses are held).

### Cases: the mechanical mates

**Hinge** (axes A, B; planes A2, B2): concentric A, B and coincident A2, B2, with the alignment of each; optionally limits on the turn of A about B's axis relative to B, measured from the zero stored at creation (the turn at the stored poses then).

**Slot** (pin A: a cylinder's axis or a point; the slot's two end faces B and B2, cylinders of equal radius with parallel axes): the pin's axis is parallel to the end axes and lies in the plane through them (3 rows; a point pin: 1 row), at a position s along the segment from B's axis to B2's: free (0 ≤ s ≤ L, an inequality), centred (s = L/2), distance (s = d) or percentage (s = p·L).

**Cam** (follower A: a point, a sphere, a cylinder or a plane; cam B: a chain of faces of B, smooth across their edges): the follower touches the cam at a foot (u, v) on one face of the chain (an unknown). A point or sphere follower: centre − S(u, v) − side · r · n(u, v) = 0 (3 rows, 2 unknowns). A cylinder follower: its axis is perpendicular to n(u, v) and passes at r from S(u, v) along n (3 rows, 3 unknowns with the point on the axis). A plane follower: its normal is anti-parallel to n(u, v) and S(u, v) lies in the plane (3 rows). A foot that leaves its face (`Range::holds` on u or v, then the face's loops) moves to the neighbouring face of the chain across the edge it crossed, by projecting the contact point onto it.

**Gear** (axes A, B: cylinders, circles or lines; ratio q > 0; reverse): A turns q times as far as B, in the opposite sense about aligned axes, in the same sense with reverse: Δτ_A = −q · Δτ_B (or +q). Each turn is measured about its own axis from the line of centres (the common normal of the two axes), so that the relation is that of meshing teeth also when a carrier moves both axes (planetary gears). Where the axes are coaxial (the common normal shorter than `LINEAR_RESOLUTION`: `Within`), the line of centres does not exist and the reference direction is a direction of the assembly fixed when the mate is created, stored. 1 row plus the two phase residuals.

**Rack and pinion** (pinion A: an axis; rack B: a line giving the direction of travel; distance per revolution L > 0 mm, the pitch circumference; reverse): the pinion's turn about its axis, from the rack's direction, and the rack's travel along its direction relative to the pinion's axis relate as Δτ_A = ±2π · Δs_B / L. 1 row plus the phase.

**Screw** (A, B: axes; pitch p > 0 mm per revolution; reverse for a left-hand thread): A's travel along B's axis relative to B and A's turn about B's axis relative to B relate as Δs = ±p · Δτ / 2π. 1 row plus the phase. The screw couples motion only; concentricity is a mate of its own, as in the earlier application.

**Universal joint** (shafts A, B: axes): the pins of the cross, y_A fixed in A across A's shaft and y_B fixed in B across B's shaft, stay perpendicular: (R_A y_A) · (R_B y_B) = 0 (1 row, times the lever). The pins are chosen at creation: y_A across both shafts (d_A × d_B), y_B across B's shaft and y_A; where the shafts are parallel at creation (`Within`), y_A is the axis of A's definition frame least parallel to d_A, made perpendicular to it. They are stored in the definitions' coordinates. The centre of the joint is held by other mates.

**Limits** (a distance or angle mate with minimum and maximum; a hinge's turn; a free slot or width; the ends of an open path): the mate's measure stays within [min, max] instead of equal to its value. A limit is an inequality: it is inactive while its measure lies inside, and holds the measure at the bound it would cross otherwise.

### Cases: what a mate's references may be

| Situation | Result |
|---|---|
| Both references in the same rigid occurrence (the same component, or two components of one rigid sub-assembly) | `Mate.SameOccurrence`: such a mate relates nothing that can move |
| Both references in known occurrences (fixed, or the assembly's base) | allowed: rows without unknowns, which hold or are in conflict |
| A reference to a pattern instance or a mirrored component | allowed: equations on the seed's and the axis carrier's unknowns by the chain rule |
| A reference whose occurrence is suppressed | the mate is suppressed with it |
| A reference that does not resolve | `Reference.Lost` (and the other codes of `OccurrenceReference::resolve`); the mate is not solved, the others are |
| The second references of width, hinge or slot on the other side than the first | `Mate.SidesMixed` |

## Definition

```text
Mate
  name:       Name                Name::numbered(None, Token::Mate, n): one token for every kind
  kind:       MateKind            the kind with its references and parameters (table)
  alignment:  Option<Alignment>   where the kind relates directions
  side:       Option<Side>        where it has a signed distance or inside/outside
  limits:     Option<(f64, f64)>  min ≤ max, in the unit of the measure
  held:       Held                what the mate keeps from its creation (table)
  suppressed: bool
```

| Kind | References (`OccurrenceReference`) | Parameters (range, unit) | Held |
|---|---|---|---|
| Coincident, Concentric, Parallel, Perpendicular, Tangent | a, b | — | — |
| Distance | a, b | d ≥ 0, mm | — |
| Angle | a, b | θ ∈ [0, π], rad | — |
| Lock | a, b (occurrences or entities in them) | — | the relative pose L |
| Symmetric | a, b, plane | — | — |
| Width | tab a, optional a2; groove b, b2 | mode (centred) | — |
| ProfileCentre | a, b | offset, mm (any sign) | — |
| Path | point a; path b (a chain: several references) | mode free / distance (mm) / percentage (0 to 100) | the foot |
| LinearCoupler | lines a, b; reference occurrences | q ≠ 0 | the travels s_A0, s_B0 |
| Hinge | axes a, b; planes a2, b2 | alignment of each pair; limits on the turn (rad) | the zero turn |
| Slot | pin a; ends b, b2 | mode free / centred / distance (mm) / percentage | — |
| Cam | follower a; cam b (a chain of faces) | side (outside / inside) | the foot |
| Gear | axes a, b | q > 0; reverse | phases τ_A, τ_B; the reference direction of coaxial axes |
| RackPinion | pinion a; rack b | L > 0, mm; reverse | phase τ_A; travel s_B0 |
| Screw | a, b | p > 0, mm; reverse | phase τ; travel s0 |
| UniversalJoint | shafts a, b | — | pins y_A, y_B |

In the file a mate is `{ "name", "kind", "a": {"path": [name, …], "reference": {…}}, "b": …, <parameters>, "alignment"?, "side"?, "limits"?, "held"?, "suppressed"? }`, the variants by their names, as in the part file. Angles are stored in radians, lengths in mm. The held values are file data: they are written by the kernel and read back exactly; the phases change with every solve that turns a coupled side.

## Algorithm

### The solve

1. **Collect.** The free components in the order of the assembly; for each, its stored pose P and lever ℓ. The coupled mates' phases and the feet of path and cam mates as further unknowns.
2. **Elements.** Resolve each reference ([assemblies.md](assemblies.md), `OccurrenceReference::resolve`) and reduce it to its element in the definition's coordinates; cached per definition revision, so a solve after a pose change only moves elements.
3. **Unknowns.** For a free component, x = (t, ℓ·ω) ∈ ℝ⁶: the pose at x is P(x) = translate(t) ∘ rotate(exp(ω)) about the centre c of the component's box at the stored pose ∘ P. At x = 0 it is the stored pose. The exponential chart is regular for |ω| < 2π, and the nearest pose has |ω| ≤ π, so a solve never meets its singularity. A turn's phase is scaled by its lever, a foot by the speed of its curve or surface at the foot, so that every unknown is in mm and weight 1 is the motion of a point.
4. **Residuals and Jacobian.** Per mate its rows (case tables), with the analytic Jacobian: a point q of a component moves by dq = dt + dω × (q − c) at x = 0 and by the Jacobian of the exponential map elsewhere. Derived poses (pattern instances, mirrors) are composed from their sources, and their Jacobians by the chain rule.
5. **Blocks.** `Matrix::blocks` on the structure of the Jacobian splits the system into independent blocks (components connected through mates among free components; a mate to a fixed component couples nothing). Each block is solved alone; blocks are ordered by their smallest component index and the result of each does not depend on the others.
6. **Solve each block.** `GaussNewton::solve(residuals, start = 0, anchor = 0, weights = 1, target = MATE_TARGET, accepted = MATE_RESOLUTION)`. Its restore phase finds a solution, its slide phase the one nearest the anchor in the weighted norm, which is the principle's least motion; "for a start that is solved and equal to anchor, nothing moves".
7. **Limits.** An active-set iteration around step 6: solve with the limits that are active (as equations at their bound); then every inactive limit whose measure lies beyond its range (`compare_with_tolerance` → `Less` than min or `Greater` than max) becomes active at that bound, and every active limit whose multiplier pulls the measure into its range is released. The multipliers come from the Jacobian at the solution: the λ with x = −Jᵀ λ in the least-squares sense (λ = −(J Jᵀ)⁺ J x, the stationarity of the least motion under the equations; least-norm where rows depend). All changes of a round are made at once, so the result does not depend on the order of the limits. At most `LIMIT_ROUNDS` rounds (twice the number of limits plus one, the most an active set without cycling needs), else `Mate.LimitsUnsettled`.
8. **Analysis** (section Degrees of freedom).
9. **Result.** For every block that solved: the new stored poses, phases and feet. A block in conflict keeps its stored poses; its mates are marked. The session stores the result in the new step of the history.

### Degrees of freedom

At the solution of each block, from the Jacobian J (rows: equations and active limits; columns: the block's unknowns):

- The null space of J (`Matrix::qr`, `null_space` with the relative threshold the sketch's analysis uses, `ANALYSIS_RATIO` times the largest column norm). The degrees of freedom of a component are the rank of the null-space basis restricted to the component's six columns: the number of independent ways it can still move, others moving along. Phases and feet are not degrees of freedom of a component.
- Redundant rows: the rows that depend on the others (the rank of J is below the number of rows). A mate all of whose dependent rows hold is redundant and allowed.
- Conflict: the residual that no motion can remove is the projection of r onto the left null space of J, r⊥ = r − J J⁺ r. The mates whose rows carry a component of r⊥ above `MATE_RESOLUTION` are in conflict, all of them: which of two contradicting mates is "the wrong one" is not decided by their order.

The null space per block is the same computation as the sketch's analysis (`pm-sketch`, `free_unknowns`, private): it moves to `pm-numerics` as one function both call (DRY).

States of a component, shown in the tree: fixed; fully defined (0 degrees of freedom); free with n degrees of freedom; in conflict (in a block with a conflict).

### Drag

`Drag { path, grab, ray }`: `grab` is the point of the occurrence under the pointer when the drag began (in the definition's coordinates, from the pick), `ray` the pointer's ray in the assembly. The target is the point of the ray nearest the grab point at its current pose. Each frame solves the block of the dragged component with one more unknown, the grab point q, the rows q − P(x)·grab = 0, q anchored at the target with the weight `DRAG_WEIGHT` and every other unknown anchored at the previous frame's solution with weight 1. `GaussNewton` keeps heavy unknowns closer to their anchors, so the grab point follows the pointer as far as the mates allow and the rest moves least. A drag of a fully defined component moves nothing.

During a drag, components with 0 degrees of freedom (from the last analysis) are treated as known: they cannot move without breaking a mate, so this gives the same result as solving them, and the drag's system is only the mechanism (tested against the full solve). Limits act as in the solve. `EndDrag` stores the last frame's poses as one step of the history.

`MoveComponent { path, pose }` (the triad, typed coordinates) is the same with the whole pose anchored: the component goes to the requested pose if its mates allow, else as near as they allow.

`PreviewMate` solves with the new or edited mate and returns the poses as a preview, without a step.

### Tolerances

| Quantity | Comparison | Tolerance | `Within` |
|---|---|---|---|
| A positional residual | `classify(r, MATE_RESOLUTION)` | `MATE_RESOLUTION` = `LINEAR_RESOLUTION` / `TENTH`, the derivation of `SKETCH_RESOLUTION`: solved poses lie within the linear resolution | holds |
| A directional or turning residual | as positional: angle times the lever | the same; at least `ANGULAR_RESOLUTION` × lever | holds |
| Alignment at creation | `side_within(a, b, lever, LINEAR_RESOLUTION)` | linear resolution over the lever | the kind's default |
| A distance of 0 between elements whose distance is a norm | `compare_with_tolerance(d, 0, LINEAR_RESOLUTION)` | linear | coincident rows |
| An angle at 0 or π | `compare_with_tolerance(θ, 0 or π, ANGULAR_RESOLUTION)` | angular | parallel rows |
| Equal radii (coincident, symmetric) | `compare_with_tolerance(ra, rb, tol_a + tol_b)` | sum of the faces' tolerances | equal |
| Coaxial gear axes | the length of the common normal against `LINEAR_RESOLUTION` | linear | coaxial: the stored direction |
| A groove (width) | \|n − n₂\| × lever against `LINEAR_RESOLUTION` | linear | `NotAGroove` |
| Parallel shafts (universal joint at creation) | `is_parallel_within(d_A, d_B, lever, LINEAR_RESOLUTION)` | linear | the frame axis of A |
| A limit | `compare_with_tolerance(m, bound, MATE_RESOLUTION)` (an angle: over the lever) | as a residual | at the bound: holds |
| Rank of J | relative to the largest column norm, `ANALYSIS_RATIO` | as the sketch | — |
| The wrap of a turn into (−π, π] | exact (`compare_exact`, the range of a wrapped angle is exact) | — | — |

The solver's target is `MATE_TARGET` = `MATE_RESOLUTION` / `TARGET_DIVISOR`, as `SKETCH_TARGET` to `SKETCH_RESOLUTION`. The two pairs of constants have the same derivation (open point 1). `DRAG_WEIGHT` is the weight of the grab point: the sketch's drag weight if the sketch has one, moved into `pm-numerics` so that both use one constant; else a new constant there, derived from the ratio of `MATE_TARGET` to the size of the model.

### Determinism

The unknowns are ordered as the components of the assembly, the rows as the mates in the order of the assembly's list; `GaussNewton` and the QR are deterministic; trigonometry from `pm-numerics`; no `HashMap` is iterated. The least-motion solution is unique, so a different order of the mates (a file written in another order) gives the same poses within `MATE_TARGET`, not bit for bit; a file opened twice gives the same bits.

### New functions in lower crates

- `pm-numerics`: the exponential map of a rotation vector and its Jacobian (closed form; the series near 0 that avoids the cancellation of 1 − cos is tested against the closed form); the per-block null space and free directions now private in the sketch's analysis; the constants `MATE_RESOLUTION`, `MATE_TARGET`, `DRAG_WEIGHT`, `LIMIT_ROUNDS`. For blocks of several hundred components, `GaussNewton` needs a sparse path (section Costs).
- `pm-analysis`: the area centroid of the region a planar face's outer loop bounds (profile centre), if no existing function gives it.

## Contracts

`MateError`, codes with data (the api's convention: the path of variants, names to `objects`, numbers to `numbers`):

| Code | Data | When |
|---|---|---|
| `Mate.Unsupported` | mate; the two element kinds | a pair outside the case tables |
| `Mate.SameOccurrence` | mate | both references in one rigid occurrence |
| `Mate.SidesMixed` | mate; the reference | a second reference on the other side |
| `Mate.RadiiDiffer` | mate; r_a, r_b | coincident or symmetric round elements of different radii |
| `Mate.NotAGroove` | mate | width faces facing the same way |
| `Mate.NotASlot` | mate | slot ends not cylinders of equal radius with parallel axes |
| `Mate.NotPlanar` | mate; the reference | a profile centre of a face that is not planar |
| `Mate.Conflict` | the mates in conflict; the largest residual | r⊥ above the resolution |
| `Mate.Unsolved` | the mates whose residuals stay above the resolution | the solver stopped above `accepted` without a proven conflict |
| `Mate.LimitsUnsettled` | the limited mates | the active set did not settle |
| `Parameter.DistanceNegative`, `AngleOutOfRange`, `LimitsReversed`, `RatioNotPositive`, `PitchNotPositive`, `PercentageOutOfRange`, `CouplerRatioZero` | mate; the value; the range | on add or edit |
| `Reference.*` | mate; path; name | from the resolution of a reference |

Preconditions (violated = bug): the residuals are finite; a pose is rigid and proper; the unknowns of a block are its columns. A mate between two known occurrences is not an error: it holds or is in conflict. The earlier application's `MateFixed` (both sides fixed) therefore has no counterpart.

## Costs

Realistic: 300 components, 900 mates. Most components are fastened to one or two others or to a fixed base, so blocks are small: the mechanisms (5 to 30 components) and the fasteners on them. The worst case is one block of all.

| Step | Cost |
|---|---|
| Elements | one resolution per reference per definition revision, O(log n) by name, plus the shape of the face (O(1) for an analytic surface) |
| Residuals and Jacobian | O(rows) per evaluation; no allocation inside (preallocated per block) |
| One step of `GaussNewton` (dense) | O(m²·n + m³) for a block of m rows and n unknowns: a mechanism of 20 components (120 unknowns) about 2·10⁶ operations, well below a millisecond; a block of 100 components about 3·10⁸, 0.1 to 0.3 s |
| Open of a solved file | one residual evaluation per block (nothing moves) and the analysis: a QR per block, O(m·n²) |
| Drag frame | only the mechanism (components with degrees of freedom left, connected to the dragged one): typically under 30 components, a few steps of under a millisecond; at 60 frames per second the solve is a small part of the frame |
| Limits | a solve per round of the active set; rounds are few (the corpus has 2 limited mates) |

A block of several hundred components makes the dense step cost seconds. `GaussNewton` then needs a sparse path: J W⁻¹ Jᵀ is sparse by the mate graph (rows share entries only through a common component), and an envelope Cholesky (`SymmetricEnvelope::cholesky`) with a bandwidth-reducing order solves it in O(m·b²) for bandwidth b. It is an optimization: it gives the result of the dense path within `MATE_TARGET` and is tested against it. It is built when an assembly with such a block is measured; the corpus' largest assembly has 100 components.

## UI

- **Mate page.** The kinds in three groups as in the earlier application (`MATE_GROUPS`): Standard (coincident, parallel, perpendicular, tangent, concentric, lock, distance, angle), Advanced (profile centre, symmetric, width, path, linear coupler; minimum and maximum on distance and angle), Mechanical (cam, slot, hinge, gear, rack and pinion, screw, universal joint). One selection box per role of the kind (table in Definition; the earlier `MATE_REFS`). When two references are selected, the kernel answers which kinds the pair supports (from the case tables) and the page offers those, the first applicable of coincident, concentric, tangent as the default. Fields: distance and angle with units, flip (alignment), outside/inside, minimum and maximum, ratio (two numbers, teeth or diameters of A and B, or the ratio itself), reverse, pitch, distance per revolution, mode of slot, width and path. The preview is `PreviewMate`; OK adds the mate.
- **Mates are a module** of the registry like a feature; the frame knows no kind.
- **Tree.** The folder Mates and the mates under each component, with markers for conflict, lost reference, suppressed; a click selects the references in the view.
- **Drag.** Dragging a component with the left button drags it (`Drag`); a free component without mates follows the pointer; the status line shows its degrees of freedom.
- **i18n keys** (the earlier application's `mate.*` keys are the source for English and German): `mate.group.standard`, `mate.group.advanced`, `mate.group.mechanical`; `mate.kind.<kind>` and `mate.tip.<kind>` for coincident, parallel, perpendicular, tangent, concentric, lock, distance, angle, profileCentre, symmetric, width, path, linearCoupler, cam, slot, hinge, gear, rackPinion, screw, universalJoint; `mate.ref.a`, `mate.ref.b`, `mate.ref.a2`, `mate.ref.b2`, `mate.ref.plane`, `mate.ref.tab`, `mate.ref.groove`, `mate.ref.path`, `mate.ref.pin`, `mate.ref.slot`, `mate.ref.follower`, `mate.ref.cam`, `mate.ref.pinion`, `mate.ref.rack`, `mate.ref.shaft`; `mate.flip`, `mate.alignment.aligned`, `mate.alignment.antiAligned`, `mate.tangent.outside`, `mate.tangent.inside`, `mate.distance`, `mate.angle`, `mate.offset`, `mate.limit`, `mate.min`, `mate.max`, `mate.ratio`, `mate.ratio.a`, `mate.ratio.b`, `mate.reverse`, `mate.pitch`, `mate.perRev`, `mate.mode.free`, `mate.mode.centred`, `mate.mode.distance`, `mate.mode.percentage`; `mate.state.holds`, `mate.state.redundant`, `mate.state.conflict`, `mate.state.lost`, `mate.state.suppressed`; `component.dof` (the count); `error.Mate.<code>` and `error.Parameter.<code>` for the codes above.

## Translation of old files

An old `mate` feature becomes a mate; its references decode to occurrence references as in [assemblies.md](assemblies.md) and are located by the located block; the old `std` references become base planes.

| Old | New |
|---|---|
| `coincident` of two axes in the old pairing (cylinders, circle with circle, circle with line) | concentric: the old equations were the axes' coincidence |
| `coincident` otherwise | coincident (circle with point: the centre, as before) |
| `concentric`, `parallel`, `perpendicular` | the same kind |
| `distance` with `distance` | distance; the old side · d gives side and d |
| `angle` with `angle`, `min`, `max` | angle: the old equation a · b = sign · cos θ is the new angle θ when the sign is +1 and π − θ when it is −1 (the bounds mapped likewise and swapped) |
| `tangent` | tangent; the old `flip` of two cylinders is inside |
| `lock` | lock; L from the translated poses (equal to the old held relative pose, since the lock held) |
| `symmetric`, `width`, `slot`, `profileCenter` (with `offset`), `path`, `cam` | the same kinds; width centred |
| `hinge` | hinge; the alignment of the planes from the old `sign2`, the zero from the old `t0` |
| `gear` with `ratio`, `flip` | gear with q = ratio, reverse = flip, alignment from the old axis sign `sa`; phases from the translated poses; the reference direction of coaxial axes from the old `world` |
| `rackPinion` | rack and pinion with L = the old lead, reverse from the old sign k, phase and travel from the translated poses |
| `screw` with `pitch` | screw, reverse from the old sign k |
| `linearCoupler` | linear coupler with the old q, reference: the assembly |
| `universalJoint` | universal joint with the old pins `ya`, `yb` |
| `flip` of any other kind | the alignment: taken from the old mate's sign (`Applied.sign`) in the located block, not recomputed |
| a mate the old regeneration failed | a suppressed mate |

The old mate was applied with its sides swapped where its first reference was of a fixed component (`moving_side`, for the kinds in `SWAPPABLE`); the located block records the mate as applied, so that the roles of A and B of the directed kinds (gear, rack and pinion, screw, coupler, joint) are those of the old equations.

The translated poses are the old final placements, so every mate holds at them and the solve on opening moves nothing; this is the check of the translation ([assemblies.md](assemblies.md)). The degrees of freedom of each component equal those the old tree marked: `(f)` fixed, `(-)` free; the earlier application did not count them, so only free against fully defined is compared.

Old error codes: `mateConflict` → `Mate.Conflict`; `mateFixed` → none (above); `mateGeometry` → `Mate.Unsupported` or the specific geometric code; `mateSameBody` → `Mate.SameOccurrence`; `mateSides` → `Mate.SidesMixed`.

## Tests

Unit tests per public function:

- Elements: each shape kind of `AnalysisWorld::shape` to its element; a circle in each of its forms against the other side's kind.
- Rows of each kind and each pair of the case tables: the residual is 0 at a constructed solution and grows linearly away from it; the analytic Jacobian against central differences; each pair outside the tables gives `Unsupported`.
- Special cases against the general case: a distance just above 0 converges to the poses of coincident as it goes to 0; an angle near 0 to the poses of parallel; the series of the exponential map against the closed form; the drag with fully defined components known against the full solve; the sparse path against the dense one.
- The solve: a free cube with one coincident moves only along the normal, by the distance (least motion); a component already satisfying its mates does not move (bit for bit); the same assembly with its mates permuted gives the same poses within `MATE_TARGET`; independent blocks solve as they would alone.
- Degrees of freedom of the standard joints: coincident planes 3, concentric cylinders 2, concentric and coincident (a hinge) 1, a slider (two coincident planes and a parallel) 1, a ball (concentric spheres) 3, lock 0.
- Redundancy and conflict: two coincident mates on the same planes are redundant and allowed; distance 10 and distance 20 between the same planes are in conflict and both reported; a conflict in one block leaves another block solved.
- Limits: inactive inside the range; active at the bound crossed; released when the pull reverses; the order of limits does not change the result.
- Coupled mates: a rack travelling three revolutions turns its pinion three turns and a gear on the pinion by the ratio of three turns (phases); gear on a moving carrier (a planetary stage) keeps the meshing relation; screw direction for right- and left-hand; universal joint with shafts at 30°: the output turn against the closed form tan φ_out = tan φ_in / cos 30°.
- Drag: a hinged arm follows the pointer around its axis; a slider along its line; a free component without mates moves with the pointer.
- File: a mate of each kind round-trips; held values are read back bit for bit.

Assembly tests: the five translated assemblies open with every mate holding and no motion; dragging the joystick's stick moves the gimbal and the pots by their mates; the gearmotor's gear train turns by its ratios.

## Open points

1. **One constant for both solvers.** `MATE_RESOLUTION` and `MATE_TARGET` have the derivation of `SKETCH_RESOLUTION` and `SKETCH_TARGET`. Recommendation: one pair of constants for every constraint solve (e.g. `CONSTRAINT_RESOLUTION`, `CONSTRAINT_TARGET`), the sketch's renamed; two constants with one derivation invite drifting apart.
2. **Flexible sub-assemblies** ([assemblies.md](assemblies.md), open point 1): their mates join the parent's solve as equations on the sub-assembly's components.
3. Recommendation: later, each a parameter of its kind, not a new kind.
4. **Gear turns from the line of centres.** The earlier application's rule, which keeps planetary stages right.
5. **The ratio of a gear** as "A turns q times as far as B" (the old meaning). Recommendation: keep it and let the page take teeth or diameters and compute q.
6. **Collision during drag**: later, with [interference.md](interference.md).
7. **Mates on pattern instances move the seed** by the chain rule. Recommendation: allow, as the principle gives it; the alternative, refusing them, would be a special rule. No file of the corpus has one.
8. **The sparse path** of `GaussNewton`: built when a measured assembly needs it (Costs).
9. **Mates in parts.** The earlier application also mated bodies of a part; no file of the corpus does. Recommendation: no mates in parts; a part file with mates between bodies translates into Transform features with the old final motions, unsupported until needed.
10. **Pairs not in the tables** (tangent of a cone and a cylinder, of two tori, coincident of a torus with anything but a point): `Unsupported` until a use needs them; each would be a row of the tables, by the same core rule.

## Links to add

- README.md, list of features: mates under the entry for assemblies.
- [assemblies.md](assemblies.md) links here (it does).
- The module documentation of the sketch's solver and analysis (`pm-sketch`): the constants and the null-space analysis it shares with the mates (open point 1, section Degrees of freedom).
