# Mates: placing components by relations

Status: signed off, not built.

This document specifies the mates of an assembly: what each kind of mate requires of the two components it relates, how a reference becomes the element a mate works with, the one rule by which all mates of an assembly are solved together, degrees of freedom, redundant and conflicting mates, dragging, limits, the coupled (mechanical) mates, tolerances, errors, costs, the UI and the translation of the earlier application's mates. The assembly itself (components, occurrences, references through occurrences, the file) is in [assemblies.md](assemblies.md). How the code is documented is in [writing-docs.md](writing-docs.md).

## Goal

Every mate kind of the earlier application, with the same meaning, solved by one rule that does not depend on the order of the mates: coincident, parallel, perpendicular, tangent, concentric, distance, angle, lock, symmetric, width, path, profile centre, slot, hinge, limits (minimum and maximum of a distance or an angle), gear, rack and pinion, screw, cam, linear coupler and universal joint. An assembly of the earlier application opens with every mate holding and every component where it was; a mechanism can be dragged at the speed of the pointer.

The earlier application solved a mate by moving the component of its first reference with the other side held, mate after mate in the order of the feature list, and chased the moved components round by round until all held (`mate.rs`, `chase`). The result depended on that order and on which side came first. This is not taken over.

## Principle

**The poses of the free components are the poses nearest to their stored poses at which every mate holds.**

1. **Unknowns.** Each placed (not fixed) component has an unknown rigid pose. Fixed components, the components inside rigid sub-assemblies and the assembly's base geometry are known. The poses of pattern instances and mirrored components are functions of other poses ([assemblies.md](assemblies.md)); they have no unknowns of their own, and a mate on them acts through those functions. The poses are the only unknowns of a solve (a drag adds the grabbed point, which carries the pull of the pointer). A mate keeps nothing that a solve changes: how far a coupled side has turned or travelled and where a follower touches its path or cam are measured from the poses the solve starts from (The branch of a measure, below). So the motion that principle 4 measures is the motion of the components and of nothing else, and a solve depends on the poses it starts from and on the mates, not on the solves before it: a file opened solves to the poses a solve from its stored poses gives.
2. **Elements.** Each reference of a mate is reduced to an element (table below) in the coordinates of its definition, and carried into the assembly by the pose of its occurrence.
3. **Mates are equations.** A mate is a set of equations on its elements (and, for limits, inequalities). Every equation is a residual in mm: a distance directly, an angle times a lever.
4. **Nearest.** Among the poses that satisfy all equations, the solve takes the one at which the components move least: the sum over the free components of |t|² + ℓ²·|ω|², with t the translation of the centre of the component's box, ω the rotation vector of the change of pose and ℓ the component's lever (half the diagonal of its definition's box; 1 mm, the unit of lengths, for a definition without extent, so that its turn weighs as a shift by the angle in mm). This is the squared motion of a typical point of the component; it does not depend on the order of mates or components, and for poses that already satisfy everything it is zero: nothing moves.
5. **States.** After the solve, the analysis of the equations at the solution gives each component's degrees of freedom, the mates that are redundant (the others make them superfluous, and they hold) and the mates in conflict (the residual no motion can remove). Redundant mates are allowed; conflicting mates leave their block of components where it was and are reported.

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

The element of a face or an edge is what `AnalysisWorld::shape` reports for it (`Shape::Plane`, `Cylinder`, `Cone` with its apex, `Sphere`, `Torus`, `Line`, `Circle`, `Vertex`, and `Free` for any other face or curve, given in a frame of its own), so a B-spline face that is a plane within its tolerance is a plane, by the one recognition the kernel has. A free surface is mated by its foot only where the other core is a point or a sphere (tangent, coincident with a point); with another core the pair is `Mate.Unsupported` until the common normal of a line or a plane with a surface exists (New functions in lower crates).

**The core and the radius.** For tangency and for distances between round elements, each element has a core: a plane is its own core (radius 0), a cylinder's core is its axis (radius r), a sphere's its centre (r), a torus' its spine circle (r), a line and a point are their own cores (0).

**The centres.** For concentric mates: a point and a sphere have a centre point; a cylinder, a cone and a line have an axis; a circle and a torus have both, an axis and a centre point on it.

**A circle takes the form of the other side.** A circle is a plane (its plane, with its centre as the point), a line (its axis) and a point (its centre) at once. In a mate it takes the form of the element on the other side: with a plane it is its plane, with a line, a cylinder or a cone its axis, with a point or a sphere its centre, with a circle a circle. This is the earlier application's pairing (`paired`), kept as the rule, so that its mates on circular edges mean the same.

### Measures

Every equation is built from four measures, each defined once:

| Measure | Of | Definition | Unit of the residual |
|---|---|---|---|
| Distance | two elements of the case tables | the length of the common normal between them (signed for a plane, by its normal) | mm |
| Angle | two directions | atan2(\|a × b\|, a · b) ∈ [0, π] | rad × lever |
| Turn | an occurrence about an axis | the signed angle about the axis from a reference direction to a direction fixed in the occurrence, both projected across the axis (`Vec3::angle_about`); its change from the start of the solve, on the branch nearest the start | rad × lever |
| Travel | an occurrence along a direction | the component along the direction of the motion of a point fixed in the occurrence, relative to a reference occurrence (default: the assembly); its change from the start of the solve | mm |

The lever of a directional or turning residual is the larger lever of the two occurrences of the mate: an angular error ε shows as a displacement ε·ℓ at the rim of the larger component, which is what the linear tolerance bounds.

### The branch of a measure

Two measures are known from the poses only up to a choice: a turn modulo a full turn, and the foot of a follower where a path or a cam offers it more than one. Neither choice is kept between solves. Each solve takes it from the poses it starts from: the stored poses, or in a drag the poses of the frame before.

**A coupling relates motions, not places.** The coupled mates (gear, rack and pinion, screw, linear coupler) relate the changes of turns and travels from the start of the solve, not the turns and travels themselves. A turning side has the turn τ₀ at the start poses, and during the solve the turn τ(P) = τ₀ + wrap(turn(P) − τ₀), with wrap into (−π, π] exact: the turn at the pose P that is nearest to the start. Its change is Δτ = τ(P) − τ₀; a travel's is Δs = s(P) − s(P₀). A gear's equation is Δτ_B = −q · Δτ_A, and so on for each kind (Cases: the mechanical mates). The phase between two coupled components is whatever their poses have, and the windings are in the poses: after a wheel has turned three times, its partner's pose has turned three times the ratio. The limits of a distance or an angle need no branch: a distance and an angle in [0, π] are functions of the poses.

| Situation | What a coupling does |
|---|---|
| Any start: a regeneration, a file opened, a mate added, edited or unsuppressed | holds: every change is 0 at the start, so a coupling moves nothing by itself |
| The mate suppressed, one wheel turned, the mate unsuppressed | keeps the new phase: the coupling relates the motions from the poses it is unsuppressed at. This is how a user sets the teeth of two gears |
| A pose typed for a fixed component | taken as it is (a fixed component is no unknown); the next solve starts from it, so the partner does not follow and the phase is the new one |
| A pose typed for a free component | the solve anchors the component there; the partner follows by the ratio of the change of its turn, taken within half a turn either way: a pose turned by 270° is a change of −90° |
| A ratio, a pitch or a distance per revolution edited | nothing moves; the new value relates the motions from there |
| A drag | frame by frame, each from the poses of the frame before: a wheel dragged through three turns takes its partner through three times the ratio |
| A solve that would change a turn by more than half a turn | takes the nearest winding; a drag never does (its frames are small), a typed pose can |
| Many frames | each frame's coupling holds to the residual of its solve, and the next frame relates the motion from there: the partner's turn against the exact ratio can drift by at most that residual per frame (in rad, the solve's residual over the lever, at most `CONSTRAINT_TARGET`/ℓ for a solve that reaches its target); nothing else accumulates |

**Feet.** A follower touches a path or a cam at a foot, and so does a point on a free surface or a free curve of the standard tables. At the start of a solve the foot is the point of the path, cam, surface or curve nearest to the follower; during the solve it is followed locally from the foot of the evaluation before (`Surface::foot` from a start; for a curve the foot of a point from a start, and the common normal of a line or a plane with a surface by the same iteration where the follower's core is a line or a plane). The residual is measured at the foot. When the foot leaves its piece of a chain, it continues on the neighbouring piece (path and cam, below).

| The start | The foot |
|---|---|
| One foot nearest: every other local minimum of the distance lies farther beyond the linear resolution (`compare_with_tolerance` of the two distances) | that foot |
| Several isolated feet equally near within the linear resolution: a follower at a crossing of the path, or as far from two of its arcs | each is a branch of the mate: the block is solved on each, and the solution of least weighted motion is taken (principle 4). Where two branches give motions equal within the constraint resolution and poses that differ beyond it, the start does not decide which way the follower goes: `Mate.FootAmbiguous`, and the block keeps its poses. Where their poses agree, either is the solution |
| No isolated foot: the distance is stationary along the path or the surface at the nearest foot (the second derivative of the squared distance along it 0 within the linear resolution: a follower at the centre of a circular piece of the path or of a spherical piece of a cam) | `Mate.FootAmbiguous`: the start gives no foot; the user moves the follower |

Neither turns nor feet are unknowns of the solve. As unknowns they would count in the least motion of principle 4, a geared wheel twice (its pose and its turn), and they would enlarge every block they belong to. As functions of the poses they cost an evaluation. Their derivatives are those of the measures: a turn's derivative by the pose is the turn's; a foot's derivative does not enter the rows at a solution, since the distance at a foot is stationary in the foot and the offset of a point from its foot is multiplied by a residual that is 0 there, and the rows leave it out, which is the approximation Gauss-Newton makes of every second-order term.

### Alignment and side

Where a mate relates two directions that may point the same way or opposite ways, the mate stores which (`Aligned`, `AntiAligned`). A signed distance to a plane likewise stores its side, and a tangency of two round elements whether it is outside (the cores at the sum of the radii, `Side::Positive`) or inside (at their difference, `Side::Negative`). What the user leaves open is chosen when the mate is added or edited, by one rule: **the choice under which the mate is nearer to holding at the stored poses**, the norm of its residuals compared with `compare_with_tolerance(·, ·, CONSTRAINT_RESOLUTION)`. For two directions this is the sign of their cosine, for a signed distance the side the element lies on, for a tangency the nearer of the two distances of the cores. `Within` (neither is nearer, e.g. perpendicular directions) takes the default of the kind: anti-aligned for two planar faces of a coincident, distance or tangent mate (faces touch face to face) and for the profiles of a profile centre (they face each other), aligned otherwise; the positive side. The page has a choice for each, the kernel's first. A choice the kind does not use stays empty.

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
| point, surface | the point lies on the surface: its distance from the surface at its foot is 0, along the normal there | 1 |
| point, curve | the point lies on the curve: its offset from the curve at its foot is 0, across the tangent there | 2 |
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

**Angle θ** (θ ∈ [0, π] rad): the angle between the directions (the second reversed when anti-aligned) is θ (1 row); for a line and a plane, the angle between the line and the plane (its elevation), π/2 minus its angle to the normal, which lies in [0, π/2]: a larger angle or limit for a line and a plane is `Parameter.AngleOutOfRange`. θ within `ANGULAR_RESOLUTION` of 0 or π is parallel (2 rows), by the same geometry as a distance of 0; θ = π/2 is not special (perpendicular has 1 row, as the angle has).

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
| surface, any element with a core | the core lies at side · r from the surface at its foot, along the normal there (the cam, below) | 1 |

**Lock**: the relative pose of the two occurrences is the one stored when the mate was created (6 rows: the translation and the rotation vector of P_b⁻¹ ∘ P_a ∘ L⁻¹, the rotation times the lever).

### Cases: the advanced mates

**Symmetric** (A, B and a plane Π of any occurrence or a base plane): B coincides with the mirror image of A in Π, by the coincident table applied to (mirror(A), B), with alignment between the mirrored direction of A and that of B. Round elements must have equal radii (`RadiiDiffer`).

**Width** (tab A and optionally A2, groove B and B2): the tab is centred in the groove. The groove's mid-plane is the plane of the points equidistant from B and B2 between them: with the normals n, n₂ of the groove's faces (out of the material, into the gap), its normal is n − n₂ and it satisfies (n − n₂) · x = n · p − n₂ · p₂. One formula for parallel faces (the plane half-way) and for faces at an angle (the bisector); faces facing the same way (n − n₂ = 0 within `LINEAR_RESOLUTION` over the lever) are no groove: `Mate.NotAGroove`. The tab: two planar faces give their mid-plane by the same formula, which coincides with the groove's (3 rows); one cylindrical face gives its axis, which lies in the groove's mid-plane (2 rows). The earlier application had centred only, and so has this design (section Not part of this design).

**Profile centre** (A, B: planar faces or circular edges): the centre of A's profile lies on the normal through the centre of B's profile at the offset (mm), the planes parallel with alignment (default anti-aligned: the faces face each other). The centre of a planar face's profile is the area centroid of the region its outer loop bounds; of a circular edge, its centre. 5 rows.

**Path** (a point of A: vertex, sketch point or circle centre; a path of B: a chain of edges or sketch curves, open or closed): the point lies on the path at its foot (piece and parameter; The branch of a measure), as a point on a curve (2 rows). The pieces are joined end to end within `LINEAR_RESOLUTION` into one chain, in the order the path lists them (`SketchPath::joined`: from the free end of the first piece, each piece run backwards where it is joined at its end; `Mate.NotAChain` where they do not form one chain); a single piece is closed where its ends meet. The start of the path is the start of that chain. When the foot leaves its piece (the local search stops at an end of it), it continues on the neighbouring piece of the chain at the shared end. At an end of an open chain the foot stays at the end. The place of the point along the path is the length of the chain from its start to the foot, plus the offset of the point from the foot along the tangent there, which is 0 inside and the overshoot beyond an end; it is continuous across the ends. The point may not pass an end: its depth in the path, the place's distance from the nearer end (negative beyond it), stays ≥ 0 (an inequality, as a limit: inactive inside, held at 0 at the end it would pass). Modes: free; a distance along the path from its start (mm) or a share of its length (0 to 1, which the page shows in percent, as every share; 1 more row: the place, on a closed chain taken on the turn nearest the target).

**Linear coupler** (A and B, any elements with a direction: lines, axes, the normals of planes; each with a reference occurrence, by default the assembly): the travels relate as Δs_B = q · Δs_A, q ≠ 0 (1 row). The travel of A is the motion of A's point along A's direction, both in the coordinates of A's reference occurrence, from the start of the solve: A's element where it lay in its reference occurrence at the start poses is a side of the mate fixed in that occurrence, and the travel is the offset of A's point from it along its direction. Likewise for B. A pair without a direction (a point, a sphere) is `Mate.Unsupported`.

### Cases: the mechanical mates

**Hinge** (axes A, B; planes A2, B2; optionally the planar faces or planes A3 of A and B3 of B across the axis, for limits): concentric A, B and coincident A2, B2, with the alignment of each; with limits, the angle between A3 and B3 stays within them, as an angle mate with limits. The references give the zero of the angle, so nothing is stored for it.

**Slot** (pin A: a cylinder's axis or a point; the slot's two end faces B and B2, cylinders of equal radius with parallel axes): the pin's axis is parallel to the end axes and lies in the plane through them (3 rows; a point pin: 1 row), at a position s along the segment from B's axis to B2's: free (0 ≤ s ≤ L, an inequality), centred (s = L/2), distance (s = d) or share (s = p·L, p in [0, 1]).

**Cam** (follower A: a point, a sphere, a cylinder or a plane; cam B: a chain of faces of B, smooth across their edges): the follower is tangent to the cam, by the core rule of the tangent mate with a surface on one side. The core of the follower (the point, the centre of the sphere, the axis of the cylinder, the plane) lies at side · r from the cam at its foot (u, v) on one face of the chain (The branch of a measure), along the normal there; r is 0 for a point and a plane. One row for every follower: touching takes one degree of freedom, whatever touches. The foot of a point or a centre is its foot on the surface; the foot of an axis is where the common normal of the axis and the surface meets the surface; the foot of a plane is where the normal of the surface is anti-parallel to the plane's. A foot that leaves its face (`Range::holds` on u or v, then the face's loops) moves to the neighbouring face of the chain across the edge it crossed, by projecting the contact point onto it.

**Gear** (axes A, B: cylinders, circles or lines; ratio q > 0; reverse): A turns q times as far as B, in the opposite sense about aligned axes, in the same sense with reverse: Δτ_A = −q · Δτ_B (or +q). Each turn is measured about its own axis from the line of centres (the common normal of the two axes), so that the relation is that of meshing teeth also when a carrier moves both axes (planetary gears). Where the axes are coaxial at the start of the solve (the common normal shorter than `LINEAR_RESOLUTION`: `Within`), the line of centres does not exist; the turns are then measured from a direction across the axis fixed in the assembly for the solve. Only changes of the turns enter the equation, and every direction fixed in the assembly gives the same changes, so none is stored. 1 row.

**Rack and pinion** (pinion A: an axis; rack B: a line giving the direction of travel; distance per revolution L > 0 mm, the pitch circumference; reverse): the pinion's turn about its axis, from the rack's direction, and the rack's travel along its direction relative to the pinion's axis relate as Δτ_A = ±2π · Δs_B / L. 1 row.

**Screw** (A, B: axes; pitch p > 0 mm per revolution; reverse for a left-hand thread): A's travel along B's axis relative to B and A's turn about B's axis relative to B relate as Δs = ±p · Δτ / 2π. 1 row. The screw couples motion only; concentricity is a mate of its own, as in the earlier application.

**Universal joint** (shafts A, B: axes): the pins of the cross, y_A fixed in A across A's shaft and y_B fixed in B across B's shaft, stay perpendicular: (R_A y_A) · (R_B y_B) = 0 (1 row, times the lever). The pins are chosen when the mate is added: y_A across both shafts (d_A × d_B), y_B across B's shaft and y_A; where the shafts are parallel then (`Within`), y_A is the axis of A's definition frame least parallel to d_A, made perpendicular to it. They are stored in the definitions' coordinates (Definition): the shafts give the axes only, and the angle of the cross in each yoke decides the joint's ratio, which varies over a turn. Chosen again at every solve, the pins would stand in the same place relative to the shafts at every start, and the output would turn with the constant ratio cos β of that place: another mechanism. The centre of the joint is held by other mates.

**Limits** (a distance or angle mate with minimum and maximum; a hinge's angle; a free slot or width; the ends of an open path): the mate's measure stays within [min, max] instead of equal to its value. A limit is an inequality: it is inactive while its measure lies inside, and holds the measure at the bound it would cross otherwise.

### Cases: what a mate's references may be

| Situation | Result |
|---|---|
| Both references in the same rigid occurrence (the same component, or two components of one rigid sub-assembly) | `Mate.SameOccurrence`: such a mate relates nothing that can move |
| Both references in known occurrences (fixed, or the assembly's base) | allowed: rows without unknowns, which hold or are in conflict |
| A reference to a pattern instance or a mirrored component | allowed: equations on the seed's and the axis carrier's unknowns by the chain rule |
| A reference whose occurrence is suppressed | the mate is suppressed with it |
| A reference that does not resolve | `Reference.Lost` (and the other codes of `OccurrenceReference::resolve`); the mate is not solved, the others are |
| The second references of width, hinge or slot, or a further piece of a path, in another occurrence than the first | `Mate.SidesMixed` |

## Definition

```text
Mate
  name:       Name                Name::numbered(None, Token::Mate, n): one token for every kind
  kind:       MateKind            the kind with its references and parameters (table)
  alignment:  Option<Alignment>   where the kind relates directions
  side:       Option<Side>        where it has a signed distance or inside/outside
  limits:     Option<(f64, f64)>  min ≤ max, in the unit of the measure
  suppressed: bool
```

What is fixed when a mate is added is part of the mate like its distance (column Fixed when added): written once, in the file, changed by no solve. The list is as short as the references allow: a value the references determine is computed from them at every solve and never stored (the zero of a hinge's angle, from its angle references; the reference direction of a gear on coaxial axes, which only changes of turns read). What the references do not give is stored:

| Kind | Value | Why the references do not give it | Taken | Changed by the user |
|---|---|---|---|---|
| Lock | the relative pose L = P_b⁻¹ ∘ P_a, `MateKind::Lock { relative }` | the references are two occurrences or objects in them; every relative pose agrees with them | from the stored poses when the mate is added | an edit of the mate takes it again from the stored poses, as adding does: an edit is the mate as the user gives it now |
| Universal joint | the pins y_A, y_B in the coordinates of the shafts' definitions | the shafts give their axes, not the angle of the cross in its yokes (Cases: the mechanical mates) | from the stored poses when the mate is added | an edit takes them again, as for the lock |

Nothing else of a mate changes after it is added except by the user: the turns, travels and feet of the coupled kinds and the path are taken at the start of every solve (The branch of a measure).

A reference of a mate is a `MateReference`: a face, edge or vertex of an occurrence or the occurrence as a whole (`On(OccurrenceReference)`), a base plane, base axis or the origin of the assembly (`Assembly(BaseGeometry)`), or of a component (`Base { path, base }`). A base object is a reference like any other: it is reduced to its element (a plane, a line, a point) in the coordinates of the occurrence it belongs to, the assembly's own fixed.

| Kind | References (`MateReference`) | Parameters (range, unit) | Fixed when added |
|---|---|---|---|
| Coincident, Concentric, Parallel, Perpendicular, Tangent | a, b | — | — |
| Distance | a, b | d ≥ 0, mm | — |
| Angle | a, b | θ ∈ [0, π], rad | — |
| Lock | a, b (occurrences or entities in them) | — | the relative pose L = P_b⁻¹ ∘ P_a |
| Symmetric | a, b, plane | — | — |
| Width | tab a, optional a2; groove b, b2 | mode (centred) | — |
| ProfileCentre | a, b | offset, mm (any sign) | — |
| Path | point a; path b (a chain: several references) | mode free / distance (mm) / share (0 to 1) | — |
| LinearCoupler | lines a, b; reference occurrences | q ≠ 0 | — |
| Hinge | axes a, b; planes a2, b2; optional angle references a3, b3 | alignment of each pair; limits on the angle of a3 and b3 (rad, in [0, π]) | — |
| Slot | pin a; ends b, b2 | mode free / centred / distance (mm) / share | — |
| Cam | follower a; cam b (a chain of faces) | side (outside / inside) | — |
| Gear | axes a, b | q > 0; reverse | — |
| RackPinion | pinion a; rack b | L > 0, mm; reverse | — |
| Screw | a, b | p > 0, mm; reverse | — |
| UniversalJoint | shafts a, b | — | pins y_A, y_B |

In the file a mate is `{ "name", "kind", "a": {"path"?: [name, …], "reference"?: {…}, "base"?: {…}}, "b": …, <parameters>, "alignment"?, "side"?, "limits"?, "suppressed"? }`, the variants by their names, as in the part file. The parameters and further references of each kind, and no others: distance `"distance"`; angle `"angle"`; lock `"relative"`; symmetric `"plane"`; width `"a2"?`, `"b2"`; profile centre `"offset"`; path `"further"?: [side, …]` and `"along"?: {"distance": mm} | {"share": s}` (anywhere where none); linear coupler `"ratio"`, `"aReference"?`, `"bReference"?` (the assembly where none); each further reference is a side like `"a"`. a side with a path and a reference is an object of an occurrence, with a path alone the occurrence as a whole, with a path and a base a base object of a component, with a base alone one of the assembly. A side, a parameter or a limit that breaks this (two of reference and base, a distance on an angle, reversed limits) is a format error of the file. Angles are stored in radians, lengths in mm. The values fixed when a mate is added (the lock's relative pose, the pins of a universal joint) are file data: written by the kernel when the mate is added or edited and read back exactly. No solve writes into a mate.

## Algorithm

### The solve

1. **Collect.** The free components in the order of the assembly; for each, its stored pose P and lever ℓ. The turns and travels of the coupled mates and the feet of the followers at the stored poses, which name the branch of their measures and are no unknowns (The branch of a measure).
2. **Elements.** Resolve each reference ([assemblies.md](assemblies.md), `OccurrenceReference::resolve`) and reduce it to its element in the definition's coordinates. An assembly keeps its last solution with the revisions of itself and of every definition it reaches; the regeneration solves an assembly again only when one of them changed (any change of a component's pose, a mate or a part it places changes one), and then reduces the references anew. A cache of the elements per definition revision, so that a solve after a pose change only moves elements, is an optimization not built yet: the reduction costs one resolution and one shape per reference, small beside the solve.
3. **Unknowns.** For a free component, x = (t, ℓ·ω) ∈ ℝ⁶: the pose at x is P(x) = translate(t) ∘ rotate(exp(ω)) about the centre c of the component's box at the stored pose ∘ P. At x = 0 it is the stored pose. The exponential chart is regular for |ω| < 2π, and the nearest pose has |ω| ≤ π, so a solve never meets its singularity. Every unknown is in mm, and weight 1 is the motion of a point of the component.
4. **Residuals and Jacobian.** Per mate its rows (case tables), with the analytic Jacobian: a point q of a component moves by dq = dt + dω × (q − c) at x = 0 and by the Jacobian of the exponential map elsewhere. Derived poses (pattern instances, mirrors) are composed from their sources, and their Jacobians by the chain rule. A turn is taken on the branch nearest its value at the start, and a foot is followed from its foot at the start: the foot found at one evaluation is the start of the search at the next within the solve (The branch of a measure).
5. **Blocks.** The components connected through mates among free components (a mate of more than two sides connects all of them: section Mates of more than two sides) (a mate to a fixed component couples nothing; a mate on a pattern instance or a mirrored component couples its seed and carriers) form the independent blocks, found by `DisjointSets` over the members of each mate. Each block is solved alone; blocks are ordered by their smallest component index and the result of each does not depend on the others.
6. **Solve each block.** `GaussNewton::solve(residuals, start = 0, anchor = 0, weights = 1, target = MATE_TARGET, accepted = MATE_RESOLUTION)`. Its restore phase finds a solution, its slide phase the one nearest the anchor in the weighted norm, which is the principle's least motion; "for a start that is solved and equal to anchor, nothing moves".
7. **Limits.** An active-set iteration around step 6: solve with the limits that are active (as equations at their bound); then every inactive limit whose measure lies beyond its range (`compare_with_tolerance` → `Less` than min or `Greater` than max) becomes active at that bound, and every active limit whose multiplier pulls the measure into its range is released. The multipliers come from the Jacobian at the solution: the λ with x = −Jᵀ λ in the least-squares sense (λ = −(J Jᵀ)⁺ J x, the stationarity of the least motion under the equations; least-norm where rows depend). All changes of a round are made at once, so the result does not depend on the order of the limits. The rounds end when a round changes nothing: the limits are settled. Changing several limits at once can also return to a set of active limits it had before, and would then repeat for ever; the sets of the rounds are kept, and a set that comes a second time ends the rounds with `Mate.LimitsUnsettled`. So do more than `LIMIT_ROUNDS` rounds, twice the number of limits of the block plus one: each limit activated once and released once and the round that finds nothing to change, which is what a motion that runs into its stops needs. That number is a budget, not a bound of the method (the sets of k limits number up to 3ᵏ); a block that exceeds it is reported instead of searched further, and keeps its stored poses like a block in conflict.
8. **Analysis** (section Degrees of freedom).
9. **Result.** For every block that solved: the new stored poses; nothing is written into the mates. A block in conflict keeps its stored poses; its mates are marked. The session stores the result in the new step of the history.

### Mates of more than two sides

A mate has a side per occurrence it reads: two for the standard kinds, three for the symmetric (A, B and the occurrence of the plane), up to four for the linear coupler (A, B and their reference occurrences). The second references of a width and the chain of a path lie in the occurrences of the first references (`Mate.SidesMixed` otherwise) and are reduced with them to one element of that side: the mid-plane of a groove or a tab, the chain. Each side is its element in the coordinates of the member it lies in, as for two sides.

A term of a mate measures between two operands. An operand is a side, or a side mirrored in the plane of another side (the symmetric: B against A mirrored in Π). A coupled term is the sum of measures with factors, held at a value (a gear: q·Δτ_A + Δτ_B = 0). The gradient of an operand by the twists of the sides is the chain rule: a side's own twist; a mirrored side's from the side's twist by the adjoint of the reflection and from the plane's twist by its conjugation (`TwistMap`, as a mirrored component follows its mirror). The rows of a mate are its terms' rows; the blocks, the degrees of freedom, redundancy and conflict read only the rows of each mate and the columns of each component, so they say for a mate of n sides what they say for one of two: a mate is redundant where its rows add nothing to the rank, in conflict where its rows carry a residual no motion removes.

### Degrees of freedom

At the solution of each block, from the Jacobian J (rows: equations and active limits; columns: the block's unknowns):

- The null space of J (`Matrix::qr`, `null_space` with the relative threshold the sketch's analysis uses, `ANALYSIS_RATIO` times the largest column norm). The degrees of freedom of a component are the rank of the null-space basis restricted to the component's six columns: the number of independent ways it can still move, others moving along.
- Redundant mates: a mate is redundant where removing all of its rows leaves the rank of J unchanged and it holds; it is allowed. This is decided per mate, not per row, and does not depend on the order of the mates (`Matrix::removable_groups`, from the rows of the left null space). A rule per row (a mate with a row that depends on earlier rows) would mark a hinge (concentric and a coincident plane) or a slider (two coincident planes and a parallel) as redundant, since the turn rows of a plane repeat those of an axis; the rule per mate marks only what the others make superfluous, e.g. the same coincident twice.
- Conflict: the residual that no motion can remove is the projection of r onto the left null space of J, r⊥ = r − J J⁺ r. The mates whose rows carry a component of r⊥ above `CONSTRAINT_RESOLUTION` are in conflict, all of them: which of two contradicting mates is "the wrong one" is not decided by their order.

The null space per block is the same computation as the sketch's analysis (`pm-sketch`, `free_unknowns`, private): it moves to `pm-numerics` as one function both call (DRY).

States of a component, shown in the tree: fixed; fully defined (0 degrees of freedom); free with n degrees of freedom; in conflict (in a block with a conflict).

### Drag

`Drag { path, grab, origin, direction }`: `grab` is the point of the occurrence under the pointer when the drag began, in the coordinates of the occurrence's definition (the viewer's pick gives it, so the UI computes no geometry), `origin` and `direction` the pointer's ray in the assembly. A drag frame answers `Placed` (the occurrences with their states, and the mates) and makes no step; frames still queued in the client are superseded by the newest. The target is the point of the ray nearest the grab point at its current pose. Each frame solves the block of the dragged component with one more unknown, the grab point q, the rows q − P(x)·grab = 0, q anchored at the target with the weight `DRAG_WEIGHT` and every other unknown anchored at the previous frame's solution with weight 1. `GaussNewton` keeps heavy unknowns closer to their anchors, so the grab point follows the pointer as far as the mates allow and the rest moves least. A drag of a fully defined component moves nothing.

During a drag, components with 0 degrees of freedom (from the last analysis) are treated as known: they cannot move without breaking a mate, so this gives the same result as solving them, and the drag's system is only the mechanism (tested against the full solve). Limits act as in the solve. The solution of a frame with known components is not the assembly's solution (it analyses the mechanism only): the frame keeps its poses, and the solution and the states come from the full solve of the next regeneration. `EndDrag` stores the last frame's poses as one step of the history.

`MoveComponent` of a free component of the root (the triad, typed coordinates) is the same with the whole pose anchored: the component goes to the requested pose if its mates allow, else as near as they allow. A fixed or suppressed component takes the pose as it is.

`PreviewMate` solves with the new or edited mate and answers `Placed` without a step: the occurrences as the solve leaves them, and the mates with their states, the new mate last, completed as `AddMate` would complete it (its alignment and side).

`MateKinds { a, b }` answers which kinds a mate between two references can have, and changes nothing: each kind of two references is completed as `AddMate` would complete it, so the case tables decide (a pair outside a kind's table is `Unsupported` for it, round elements to coincide must have equal radii, a profile of a face must be planar), not the page. A kind with a further role that two references do not fill (the plane of a symmetric mate, the second face of a groove) is not asked: it is decided once that role is filled, and the page offers it whenever its first two roles are filled. A path and a linear coupler are asked with their further roles empty (a path of the one piece b, a coupler in the assembly). Whether a pair has a row does not depend on a distance's or an angle's value, so the question asks with 0. A lock relates any two occurrences, so every pair that resolves has a kind. A reference in a suppressed occurrence has no element: every kind of two references is answered, as `AddMate` takes a mate of any kind on it and the solve decides it once the occurrence is unsuppressed. A reference that does not resolve and a pair in one rigid occurrence are refused as `AddMate` refuses them. The answer also names the kind a new mate of the pair takes first: the first of coincident, concentric and tangent the pair supports (the mates that put the two elements onto each other as far as their forms allow), else the first kind it supports in the kernel's order of the kinds (coincident, concentric, parallel, perpendicular, tangent, distance, angle, lock).

Deleting components deletes the mates with a reference in them only when the request says so (`DeleteComponents { with_mates }`, the command Delete with Mates); otherwise those mates stay and fail with their lost reference until the user points them elsewhere or deletes them.

### Tolerances

| Quantity | Comparison | Tolerance | `Within` |
|---|---|---|---|
| A positional residual | `classify(r, CONSTRAINT_RESOLUTION)` | `CONSTRAINT_RESOLUTION` = `LINEAR_RESOLUTION` / `TENTH`, today's `SKETCH_RESOLUTION` under the name both solves share: solved positions lie within the linear resolution | holds |
| A directional or turning residual | as positional: angle times the lever | the same; at least `ANGULAR_RESOLUTION` × lever | holds |
| Alignment at creation | `side_within(a, b, lever, LINEAR_RESOLUTION)` | linear resolution over the lever | the kind's default |
| A distance of 0 between elements whose distance is a norm | `compare_with_tolerance(d, 0, LINEAR_RESOLUTION)` | linear | coincident rows |
| An angle at 0 or π | `compare_with_tolerance(θ, 0 or π, ANGULAR_RESOLUTION)` | angular | parallel rows |
| Equal radii (coincident, symmetric) | `compare_with_tolerance(ra, rb, tol_a + tol_b)` | sum of the faces' tolerances | equal |
| Coaxial gear axes | the length of the common normal against `LINEAR_RESOLUTION` | linear | coaxial: a direction fixed in the assembly for the solve, which only changes of turns read |
| A groove (width) | \|n − n₂\| × lever against `LINEAR_RESOLUTION` | linear | `NotAGroove` |
| Parallel shafts (universal joint at creation) | `is_parallel_within(d_A, d_B, lever, LINEAR_RESOLUTION)` | linear | the frame axis of A |
| A limit | `compare_with_tolerance(m, bound, MATE_RESOLUTION)` (an angle: over the lever) | as a residual | at the bound: holds |
| Rank of J | relative to the largest column norm, `ANALYSIS_RATIO` | as the sketch | — |
| The wrap of a turn into (−π, π] | exact (`compare_exact`, the range of a wrapped angle is exact) | — | — |

The solver's target is `CONSTRAINT_TARGET` = `CONSTRAINT_RESOLUTION` / `TARGET_DIVISOR`, today's `SKETCH_TARGET`. The resolution and the target of the sketch and of the mates have one derivation (a solved position lies within the linear resolution, and the solver aims a margin below what counts as solved) and `GaussNewton` is tuned to that target. So there is one pair of constants for every constraint solve: the sketch's two are renamed, and no second pair is defined beside them, which would have to be kept equal by hand. `DRAG_WEIGHT` is the weight of the grab point: the sketch's weight of a dragged point (`pm_sketch::DRAG_WEIGHT`), which moves into `pm-numerics` so that both solves use one constant.

### Determinism

The unknowns are ordered as the components of the assembly, the rows as the mates in the order of the assembly's list; `GaussNewton` and the QR are deterministic; trigonometry from `pm-numerics`; no `HashMap` is iterated. The least-motion solution is unique, so a different order of the mates (a file written in another order) gives the same poses within `CONSTRAINT_TARGET`, not bit for bit; a file opened twice gives the same bits.

### New functions in lower crates

- `pm-numerics`: the exponential map of a rotation vector and its Jacobian (closed form; the series near 0 that avoids the cancellation of 1 − cos is tested against the closed form); the per-block null space and free directions now private in the sketch's analysis, with their threshold `ANALYSIS_RATIO`; the constants `CONSTRAINT_RESOLUTION` and `CONSTRAINT_TARGET` (the sketch's, renamed) and `DRAG_WEIGHT` (the sketch's, moved). The budget of the limits is a formula of the number of limits and has no constant. For blocks of several hundred components, `GaussNewton` needs a sparse path (section Costs).
- `pm-analysis`: the area centroid of the region a planar face's outer loop bounds (profile centre), if no existing function gives it.
- `pm-geometric-algorithms`: the foot of a point on a curve from a start, beside the projection of `curve_distance`, and the common normal of a line or a plane with a surface from a start, beside `Surface::foot`; each only if no existing function gives it.

## Contracts

`MateError`, codes with data (the api's convention: the path of variants, names to `objects`, numbers to `numbers`):

| Code | Data | When |
|---|---|---|
| `Mate.Unsupported` | mate (the two element kinds stay in the kernel's error: a code carries names and numbers only) | a pair outside the case tables |
| `Mate.SameOccurrence` | mate | both references in one rigid occurrence |
| `Mate.SidesMixed` | mate | a second reference of a width, a further piece of a path (and of a hinge or a slot) in another occurrence than the first |
| `Mate.RadiiDiffer` | mate; r_a, r_b | coincident or symmetric round elements of different radii |
| `Mate.NotAGroove` | mate | width faces facing the same way |
| `Mate.NotASlot` | mate | slot ends not cylinders of equal radius with parallel axes |
| `Mate.NotPlanar` | mate | a profile centre of a face that is not planar |
| `Mate.NotAChain` | mate | the pieces of a path do not join end to end into one chain |
| `Mate.Conflict` | the mates in conflict; the largest residual | r⊥ above the resolution |
| `Mate.Unsolved` | the mates whose residuals stay above the resolution | the solver stopped above `accepted` without a proven conflict |
| `Mate.LimitsUnsettled` | the limited mates of the block | the active set came back to a set it had, or used up its rounds |
| `Mate.FootLost` | mate | a follower whose foot leaves the chain where the chain does not continue, or whose local search or length does not converge |
| `Mate.FootAmbiguous` | mate | the start gives no foot: no isolated nearest foot, or two branches with equal motion and different poses (The branch of a measure) |
| `Parameter.DistanceNegative`, `AngleOutOfRange`, `LimitsReversed`, `RatioNotPositive`, `PitchNotPositive`, `ShareOutOfRange`, `CouplerRatioZero` | mate; the value; the range | on add or edit |
| `Parameter.MateMalformed` | mate | a whole occurrence as the reference of a kind that relates objects, or the name of an edited mate that names no mate |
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

Measured (the cost test of `pm-assembly`, on the development machine, optimized build): 50 components and 100 mates in 10 independent mechanisms of a fixed base and four sliding blocks each. The first solve, which moves every free component, takes about 3.5 ms; a solve that finds every mate holding about 2 ms; a drag frame of the top of one stack about 1.9 ms (median of 30 frames, the slowest 3.1 ms). A frame is far below the 16 ms of a frame at 60 frames per second, so the cache of the elements per definition revision (The solve, step 2) is not needed for such an assembly and is not built.

A block of several hundred components makes the dense step cost seconds. `GaussNewton` then needs a sparse path: J W⁻¹ Jᵀ is sparse by the mate graph (rows share entries only through a common component), and an envelope Cholesky (`SymmetricEnvelope::cholesky`) with a bandwidth-reducing order solves it in O(m·b²) for bandwidth b. It is an optimization: it gives the result of the dense path within `CONSTRAINT_TARGET` and is tested against it. It is built when an assembly with such a block is measured; the corpus' largest assembly has 100 components.

## UI

- **Mate page.** The kinds in three groups as in the earlier application (`MATE_GROUPS`): Standard (coincident, parallel, perpendicular, tangent, concentric, lock, distance, angle), Advanced (profile centre, symmetric, width, path, linear coupler; minimum and maximum on distance and angle), Mechanical (cam, slot, hinge, gear, rack and pinion, screw, universal joint). One selection box per role of the kind (table in Definition; the earlier `MATE_REFS`): a role takes faces, edges and vertices of components and the base planes, a role of a lock and the reference occurrences of a linear coupler take components as a whole (a pick on a face takes its component), and the pieces of a path are one box of several pieces, a piece picked again taken out. A pick goes into the active box; afterwards the first required box that is still empty becomes active, else the box stays active, so that a pick then replaces what it holds (adds a piece, in the box of a path). An optional box (the second face of a tab, the reference occurrences) is filled only where the user makes it active. When two references are selected, the page asks the kernel which kinds the pair supports (`MateKinds`, section Drag) and offers those, in its own order. The kind on the page stays where the pair supports it, else it becomes the kind the kernel names first for the pair, with its alignment, side and limits reset as on a change of the kind. A reference can be taken out of its box (the box then takes the next pick); while a reference is missing, every kind is offered, so that a lock between whole components can become another kind once faces are picked. Fields: distance and angle with units, flip (alignment), outside/inside, minimum and maximum, ratio (two numbers, teeth or diameters of A and B, or the ratio itself), reverse, pitch, distance per revolution, mode of slot, width and path. The preview is `PreviewMate`; OK adds the mate.
- **Mates are a module** of the registry like a feature; the frame knows no kind.
- **Tree.** The folder Mates and the mates under each component, with markers for conflict, lost reference, suppressed; a click selects the mate, and the view shows the components it relates as selected (the view emphasizes components, not faces of occurrences). A component shows `(-)` while it has degrees of freedom (the count in its tip), `(+)` while it is in a block in conflict, `(f)` fixed, nothing when fully defined.
- **Drag.** Dragging a component with the left button drags it (`Drag`); a free component without mates follows the pointer. The degrees of freedom are shown in the tip of the component's marker in the tree; the status line does not show them yet.
- **Picking in the 3D view.** The view picks the faces of components, and where a page asks for them their edges and vertices (`placementEdge`, `placementVertex`), each answered with the component's placement and the object's kind and name in its definition; a vertex before an edge before a face, an edge or a vertex only where no face of a component lies in front of it. The page names a reference by the kind of its object, which the meshes of the component's definition give.
- **Built so far.** The page offers the standard and the advanced kinds in their groups, the kinds of the group of its kind in one list, with the boxes of the kind's roles and its values (offset, place along a path, ratio). The icons of the kinds are those of the sketch relations of the same meaning (coincident, parallel, perpendicular, tangent, concentric; fix for the lock, dimension for distance and angle; the profile centre concentric, the symmetric mate symmetric, the width midpoint, the path point on a curve, the linear coupler equal lengths); the mates have no icons of their own yet.
- **i18n keys** (the earlier application's `mate.*` keys are the source for English and German): `mate.group.standard`, `mate.group.advanced`, `mate.group.mechanical`; `mate.kind.<kind>` and `mate.tip.<kind>` for coincident, parallel, perpendicular, tangent, concentric, lock, distance, angle, profileCentre, symmetric, width, path, linearCoupler, cam, slot, hinge, gear, rackPinion, screw, universalJoint; `mate.group` (the label of the choice of the group); `mate.ref.a`, `mate.ref.b`, `mate.ref.a2`, `mate.ref.b2`, `mate.ref.plane`, `mate.ref.tab`, `mate.ref.groove`, `mate.ref.point`, `mate.ref.path`, `mate.ref.aReference`, `mate.ref.bReference`, `mate.ref.pin`, `mate.ref.slot`, `mate.ref.follower`, `mate.ref.cam`, `mate.ref.pinion`, `mate.ref.rack`, `mate.ref.shaft`; `mate.refHint`, `mate.refHintLock`, `mate.refHintPath`, `mate.refHintOccurrence` (what an empty box asks for); `asm.onFace`, `asm.onEdge`, `asm.onVertex`, `asm.onObject` (a reference by the kind of its object); `mate.flip`, `mate.alignment.aligned`, `mate.alignment.antiAligned`, `mate.tangent.outside`, `mate.tangent.inside`, `mate.distance`, `mate.angle`, `mate.offset`, `mate.limit`, `mate.min`, `mate.max`, `mate.ratio`, `mate.ratio.a`, `mate.ratio.b`, `mate.reverse`, `mate.pitch`, `mate.perRev`, `mate.mode`, `mate.mode.free`, `mate.mode.centred`, `mate.mode.distance`, `mate.mode.share`, `mate.share`; `mate.state.holds`, `mate.state.redundant`, `mate.state.conflict`, `mate.state.lost`, `mate.state.suppressed`; `component.dof` (the count); `error.Mate.<code>` and `error.Parameter.<code>` for the codes above.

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
| `hinge` | hinge; the alignment of the planes from the old `sign2`; old limits on the turn need angle references, which the old mate does not name: the hinge without its limits, reported |
| `gear` with `ratio`, `flip` | gear with q = ratio, reverse = flip, alignment from the old axis sign `sa` |
| `rackPinion` | rack and pinion with L = the old lead, reverse from the old sign k |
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
- Rows of each kind and each pair of the case tables: the residual is 0 at a constructed solution and grows linearly away from it; the analytic Jacobian against central differences; the number of degrees of freedom the pair takes is the number of its rows (a cam takes one for every kind of follower); each pair outside the tables gives `Unsupported`.
- Special cases against the general case: a distance just above 0 converges to the poses of coincident as it goes to 0; an angle near 0 to the poses of parallel; the series of the exponential map against the closed form; the drag with fully defined components known against the full solve; the sparse path against the dense one.
- The branch of a measure, each case of its tables: a coupling holds at every start (a mate added, a file opened, a mate unsuppressed after one side was turned: the new phase kept; a pose typed for a fixed component: the partner stays); a pose typed for a free component turns its partner by the ratio of the change within half a turn; a drag frame by frame through three turns takes the partner through three times the ratio, its turn against the exact value with the drift per frame reported; an assembly saved after such a drag opens to its stored poses; a foot is the nearest at the start and is followed from there; two equally near feet are solved as branches and the least motion decides, a tie with different poses is `FootAmbiguous`, a follower at the centre of a circular path is `FootAmbiguous`; a foot crosses from one piece of a chain to the next and from one face of a cam to the next; a point follower stops at the end of an open path.
- Least motion counts the components only: two wheels of equal lever coupled by a gear of ratio 1, one of them forced to turn by a mate, share the motion as two wheels coupled by a lock of their turns would, and a follower's sliding along its path costs nothing beyond the motion of the components.
- The solve: a free cube with one coincident moves only along the normal, by the distance (least motion); a component already satisfying its mates does not move (bit for bit); the same assembly with its mates permuted gives the same poses within `CONSTRAINT_TARGET`; independent blocks solve as they would alone.
- Degrees of freedom of the standard joints: coincident planes 3, concentric cylinders 2, concentric and coincident (a hinge) 1, a slider (two coincident planes and a parallel) 1, a ball (concentric spheres) 3, lock 0.
- Redundancy and conflict: two coincident mates on the same planes are redundant and allowed; distance 10 and distance 20 between the same planes are in conflict and both reported; a conflict in one block leaves another block solved.
- Limits: inactive inside the range; active at the bound crossed; released when the pull reverses; the order of limits does not change the result; a constructed block whose active set repeats is reported `LimitsUnsettled` and keeps its poses.
- Coupled mates: a rack dragged through three revolutions of its pinion, frame by frame, turns the pinion three turns and a gear on the pinion by the ratio of three turns; gear on a moving carrier (a planetary stage) keeps the meshing relation; screw direction for right- and left-hand; universal joint with shafts at 30°: the output turn against the closed form tan φ_out = tan φ_in / cos 30°.
- Drag: a hinged arm follows the pointer around its axis; a slider along its line; a free component without mates moves with the pointer.
- Mates of more than two sides: the existing tests of the two-sided kinds unchanged; a symmetric mate with the plane on a free component moves the plane's component as well; the degrees of freedom, redundancy and conflict of a symmetric and a linear coupler as for two sides; the Jacobian of a mirrored operand against central differences.
- File: a mate of each kind round-trips; the values fixed when a mate is added are read back bit for bit.

Assembly tests: the five translated assemblies open with every mate holding and no motion; dragging the joystick's stick moves the gimbal and the pots by their mates; the gearmotor's gear train turns by its ratios.

## State of the implementation

Built: the exponential map of a rotation vector, its Jacobian and the logarithm (`pm-numerics`); one pair of constants and one null-space analysis for the sketch and the mates; the elements of every reference; the measures and the rows of the standard kinds (coincident, concentric, parallel, perpendicular, tangent, distance, angle with limits, lock) with their analytic gradients; the solve with least motion, blocks, limits, conflicts, redundancy and degrees of freedom; in the assembly the list of mates, the file, the solve at the end of every regeneration, Move Component by the mates, the drag and the deletion with or without mates; in the session and the protocol the requests and replies of section Drag (with the kinds a pair supports) and the states of components and mates; in the UI the page of the standard kinds with its preview and the kinds of its pair, the tree, the drag, Delete with Mates, Suppress and Unsuppress.

Built with the advanced kinds: the mates of more than two sides (sides, operands mirrored in a plane, coupled terms); the symmetric mate, the width, the profile centre, the path and the linear coupler with their rows and the codes they raise (`Mate.SidesMixed`, `NotAGroove`, `NotPlanar`, `NotAChain`, `FootLost`, `FootAmbiguous`; `Parameter.ShareOutOfRange`, `CouplerRatioZero`); the travels of a linear coupler from the start of the solve; the foot of a path's point, nearest at the start and followed across the pieces of the chain, with the branches of equally near feet and the end of an open path as a limit; through the file, the session, the protocol and the page, with the picking of edges and vertices of components.

Not built yet, each a part of this design that the built part does not depend on:

- The mechanical kinds, the turns of the branch of a measure and the codes only they raise (`Mate.NotASlot`; `Parameter.RatioNotPositive`, `PitchNotPositive`). The feet of the free surfaces and curves of the standard tables are taken as built before the advanced kinds: a surface's from the middle of its region, a curve's by its global projection at every evaluation.
- The cache of elements per definition revision (The solve, step 2).
- The degrees of freedom in the status line (UI).
- The translation of old mates (Translation of old files). It needs, per old mate, the elements its references resolved to and its old sign from the located block ([assemblies.md](assemblies.md), item 2 of what the translator needs), which no file carries until the locator is rebuilt ([fwpart-compatibility.md](fwpart-compatibility.md)), and the decoding of old face names to occurrence references, which the component patterns and the exploded lumps need as well. An old assembly with a mate stays `Unsupported` in translation.
- Icons of the mates' own.

## Not part of this design

- Each would be a parameter of its kind, not a new kind.
- **Collision during a drag** (stopping at contact, physical dynamics). It would build on [interference.md](interference.md).
- **Flexible sub-assemblies** ([assemblies.md](assemblies.md)): their mates would join the parent's solve as equations on the sub-assembly's components.
- **Mates in parts.** The earlier application also mated bodies of a part; no file of the corpus does. A part file with mates between bodies is `Unsupported` in translation; it would translate into Transform features with the old final motions.
- **Pairs outside the case tables** (tangent of a cone and a cylinder, of two tori, coincident of a torus with anything but a point) are `Unsupported`. Each would be a row of the tables by the core rule, added when a use needs it.
- **The sparse path of `GaussNewton`** is an optimization of the dense one and is built when a measured assembly needs it (Costs).

## Open points

Nothing is left for a decision. What the draft asked is decided in the text: the sketch and the mates share one pair of constants ("Tolerances"); a gear's turns are measured from the line of centres and its ratio means "A turns q times as far as B", both as in the earlier application, whose files say so; the page takes teeth or diameters and computes q ("UI"); a mate on a pattern instance acts on the seed by the chain rule, because refusing it would be a rule of its own ("Cases: what a mate's references may be").

## Links to add

- README.md, list of features: mates under the entry for assemblies.
- [assemblies.md](assemblies.md) links here (it does).
- The module documentation of the sketch's solver and analysis (`pm-sketch`): the constants and the null-space analysis it shares with the mates (sections Tolerances and Degrees of freedom).
