# Mates: placing components by relations

Status: signed off and built. The importer supports the kinds of mates used in the corpus.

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

The element of a face or an edge is what `AnalysisWorld::shape` reports for it (`Shape::Plane`, `Cylinder`, `Cone` with its apex, `Sphere`, `Torus`, `Line`, `Circle`, `Vertex`, and `Free` for any other face or curve, given in a frame of its own), so a B-spline face that is a plane within its tolerance is a plane, by the one recognition the kernel has. A free surface is mated by its foot where the other core is a point, a sphere's centre or a line (the axis of a cylinder): tangent, coincident with a point (The branch of a measure, Feet). With a plane as the other core the pair is `Mate.Unsupported`: a plane touches a surface made by extrusion along a line, and no foot of it is isolated (section Not part of this design).

**The core and the radius.** For tangency and for distances between round elements, each element has a core: a plane is its own core (radius 0), a cylinder's core is its axis (radius r), a sphere's its centre (r), a torus' its spine circle (r), a line and a point are their own cores (0).

**The centres.** For concentric mates: a point and a sphere have a centre point; a cylinder, a cone and a line have an axis; a circle and a torus have both, an axis and a centre point on it.

**A circle takes the form of the other side.** A circle is a plane (its plane, with its centre as the point), a line (its axis) and a point (its centre) at once. In a mate it takes the form of the element on the other side: with a plane it is its plane, with a line, a cylinder or a cone its axis, with a point or a sphere its centre, with a circle a circle. This is the earlier application's pairing (`paired`), kept as the rule, so that its mates on circular edges mean the same.

### Measures

Every equation is built from four measures, each defined once:

| Measure | Of | Definition | Unit of the residual |
|---|---|---|---|
| Distance | two elements of the case tables | the length of the common normal between them (signed for a plane, by its normal) | mm |
| Angle | two directions | atan2(\|a × b\|, a · b) ∈ [0, π] | rad × lever |
| Turn | an occurrence about an axis | the signed angle about the axis from a reference direction to a direction fixed in the occurrence across the axis, the reference projected across the axis (`Vec3::angle_about`); its change from the start of the solve, on the branch nearest the start. The reference is the kind's (Cases: the mechanical mates): the line of centres of two axes, the direction of a rack, a direction fixed in the other occurrence; its sign and its length do not matter, as only changes are read | rad × lever |
| Travel | an occurrence along a direction | the offset of a point fixed in the occurrence from a point of a reference along the direction; its change from the start of the solve. The reference is the kind's: the point where the occurrence's element lay in its reference occurrence at the start (linear coupler), the axis of a pinion (rack and pinion), the axis of a nut (screw) | mm |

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
| Many frames | each frame's coupling holds to the residual its solve leaves, and the next frame relates the motion from there, so what a solve leaves adds up over the frames. A solve that reaches its target therefore refines its solution to the rounding of the model (`GaussNewton::refine` to `MODEL_SPACING`; The solve, step 6): Newton converges quadratically there, so one or two more steps take the residual from the target to the rounding. The partner's turn against the exact ratio drifts by at most `MODEL_SPACING`/ℓ per frame, about 10⁻¹¹ rad for a lever of 10 mm, and in fact by the rounding of the residuals, which does not grow with the frames. A solve stopped at its target would leave a residual of the same sign every frame, which grows with them |

**Feet.** A follower touches a target at a foot: a point lies on a curve or a path, a point, the centre of a sphere or the axis of a cylinder touches a surface or a cam. Every foot is found by one rule, whatever mate asks for it:

- **The targets.** A chain of curves: a path, and a free curve of the standard tables as a chain of its one piece. A chain of faces: a cam, and a free surface of the standard tables as a chain of its one face. A face of a chain is its surface over the box of its parameters, whatever kind the surface is.
- **The followers.** A point (a vertex, a sketch point, the centre of a circle or of a sphere) and a line (the axis of a cylinder). The foot of a point is the place of the target nearest to it: on a face Newton on the squared distance over the face's parameters (`Surface::foot_within`). The foot of a line is where the common normal of the line and the target meets the target: the point of the line at the parameter t where h(t), half the squared distance of the line's point from the target, is least, with the foot of that point. Its slope is h′ = (L(t) − S)·d, the offset of the line's point from its foot along the line, and its curvature h″ = 1 − d·S′, with S′ the speed of the foot as the point runs along the line (`SurfaceDerivatives::foot_rate`); Newton steps t by −h′/h″ until h′ lies within the linear resolution. Where h′ lies within it at once, the point of the line is the foot whatever h″ is: so it is where the line touches along a ruling (a roller on a cam made by extrusion along the roller's axis, h′ = h″ = 0), where every place of the ruling has the same distance and the same normal. Where h′ does not and h″ times the lever is not positive beyond the linear resolution, the target bends toward the line faster than the line runs, and no nearest place lies ahead (`Mate.FootLost`).
- **The start.** At the start of a solve the target offers the follower the places from which a foot is searched: of each piece of a chain of curves every local minimum of the distance (`PreparedCurve::feet`) and its two ends; of each face of a chain of faces the foot followed from the middle of each cell of the spans of its surface (`SurfaceEval::spans`), for a line from the point of the line nearest to that middle. A place at which the distance is stationary but not least (a saddle, or the farthest place of a face curved toward the follower, where the follower lies beyond the centre of curvature) is no start: the distance there is not a minimum, and the follow would leave it. The foot is the nearest of these places; the others within the linear resolution of it are as near (table below).
- **The follow.** During the solve the foot is followed locally from the foot of the evaluation before: Newton on the piece or the face (`foot_near`, `Surface::foot_within`). Where it stops at an end of its piece or on the rim of its face's box, it continues on the neighbouring piece of the chain at the shared end, or on the face of the chain the contact point lies on within the linear resolution, from the foot of the contact point there; that face may be the same face at its other parameters, across the seam of a closed face. A search crosses at most as many rims as the chain has faces. At an end of an open chain the foot stays at the end, and on a rim with no face beyond it the foot stays on the rim.
- **The residual** is measured at the foot: a point on a curve by its offsets across the tangent (2 rows); a core touching a surface by its signed distance along the normal there, less side · r (1 row).

| The start | The foot |
|---|---|
| One foot nearest: every other place lies farther beyond the linear resolution (`compare_with_tolerance` of the two distances) | that foot |
| Several isolated feet equally near within the linear resolution: a follower at a crossing of the path, or as far from two arcs of it, or from two bumps of a surface | each is a branch of the mate: the block is solved on each, and the solution of least weighted motion is taken (principle 4). Where two branches give motions equal within the constraint resolution and poses that differ beyond it, the start does not decide which way the follower goes: `Mate.FootAmbiguous`, and the block keeps its poses. Where their poses agree, either is the solution |
| No isolated foot: the point (of a line: its point at the foot) lies within the linear resolution of a centre of curvature of the target at the nearest foot (its distance times a principal curvature 1 within the linear resolution over the distance), so that the places nearby are as near and have other normals (a follower at the centre of a circular piece of a path, on the axis of a cylindrical face, at the centre of a spherical one) | `Mate.FootAmbiguous`: the start gives no foot; the user moves the follower. A line touching along a ruling is no such case: along the ruling the normal stays |

Neither turns nor feet are unknowns of the solve. As unknowns they would count in the least motion of principle 4, a geared wheel twice (its pose and its turn), and they would enlarge every block they belong to. As functions of the poses they cost an evaluation. Their derivatives are those of the measures: a turn's derivative by the pose is the turn's; a foot's derivative does not enter the rows at a solution, since the distance at a foot is stationary in the foot and the offset of a point from its foot is multiplied by a residual that is 0 there, and the rows leave it out, which is the approximation Gauss-Newton makes of every second-order term.

### Alignment and side

Where a mate relates two directions that may point the same way or opposite ways, the mate stores which (`Aligned`, `AntiAligned`). A signed distance to a plane likewise stores its side, and a tangency of two round elements whether it is outside (the cores at the sum of the radii, `Side::Positive`) or inside (at their difference, `Side::Negative`). What the user leaves open is chosen when the mate is added or edited, by one rule: **the choice under which the mate is nearer to holding at the stored poses**, the norm of its residuals compared with `compare_with_tolerance(·, ·, CONSTRAINT_RESOLUTION)`. For two directions this is the sign of their cosine, for a signed distance the side the element lies on, for a tangency the nearer of the two distances of the cores. Where both choices of an alignment are as near, which is so for every coupling (it holds at every start), the alignment is the one under which the two directions it pairs are nearer to agreeing, the rule applied to a parallel mate of them: the sign of their cosine. `Within` again (perpendicular directions) takes the default of the kind: anti-aligned for two planar faces of a coincident, distance or tangent mate (faces touch face to face) and for the profiles of a profile centre (they face each other), aligned otherwise; the positive side. The page has a choice for each, the kernel's first. A choice the kind does not use stays empty. A kind with two pairs of directions (the hinge: its axes and its planes) has an alignment for each, chosen by the same rule for each pair, as its rows of each pair are separate terms.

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
| surface; point, sphere or cylinder | the core (the point, the centre, the axis) lies at side · r from the surface at its foot, along the normal there (The branch of a measure, Feet; the cam, below) | 1 |

**Lock**: the relative pose of the two occurrences is the one stored when the mate was created (6 rows: the translation and the rotation vector of P_b⁻¹ ∘ P_a ∘ L⁻¹, the rotation times the lever).

### Cases: the advanced mates

**Symmetric** (A, B and a plane Π of any occurrence or a base plane): B coincides with the mirror image of A in Π, by the coincident table applied to (mirror(A), B), with alignment between the mirrored direction of A and that of B. Round elements must have equal radii (`RadiiDiffer`).

**Width** (tab A and optionally A2, groove B and B2): the tab is centred in the groove. The groove's mid-plane is the plane of the points equidistant from B and B2 between them: with the normals n, n₂ of the groove's faces (out of the material, into the gap), its normal is n − n₂ and it satisfies (n − n₂) · x = n · p − n₂ · p₂. One formula for parallel faces (the plane half-way) and for faces at an angle (the bisector); faces facing the same way (n − n₂ = 0 within `LINEAR_RESOLUTION` over the lever) are no groove: `Mate.NotAGroove`. The tab: two planar faces give their mid-plane by the same formula, which coincides with the groove's (3 rows); one cylindrical face gives its axis, which lies in the groove's mid-plane (2 rows). The earlier application had centred only, and so has this design (section Not part of this design).

**Profile centre** (A, B: planar faces or circular edges): the centre of A's profile lies on the normal through the centre of B's profile at the offset (mm), the planes parallel with alignment (default anti-aligned: the faces face each other). The centre of a planar face's profile is the area centroid of the region its outer loop bounds; of a circular edge, its centre. 5 rows.

**Path** (a point of A: vertex, sketch point or circle centre; a path of B: a chain of edges or sketch curves, open or closed): the point lies on the path at its foot (piece and parameter; The branch of a measure), as a point on a curve (2 rows). The pieces are joined end to end within `LINEAR_RESOLUTION` into one chain, in the order the path lists them (`SketchPath::joined`: from the free end of the first piece, each piece run backwards where it is joined at its end; `Mate.NotAChain` where they do not form one chain); a single piece is closed where its ends meet. The start of the path is the start of that chain. When the foot leaves its piece (the local search stops at an end of it), it continues on the neighbouring piece of the chain at the shared end. At an end of an open chain the foot stays at the end. The place of the point along the path is the length of the chain from its start to the foot, plus the offset of the point from the foot along the tangent there, which is 0 inside and the overshoot beyond an end; it is continuous across the ends. The point may not pass an end: its depth in the path, the place's distance from the nearer end (negative beyond it), stays ≥ 0 (an inequality, as a limit: inactive inside, held at 0 at the end it would pass). Modes: free; a distance along the path from its start (mm) or a share of its length (0 to 1, which the page shows in percent, as every share; 1 more row: the place, on a closed chain taken on the turn nearest the target).

**Linear coupler** (A and B, any elements with a direction: lines, axes, the normals of planes; each with a reference occurrence, by default the assembly): the travels relate as Δs_B = q · Δs_A, q ≠ 0 (1 row). The travel of A is the motion of A's point along A's direction, both in the coordinates of A's reference occurrence, from the start of the solve: A's element where it lay in its reference occurrence at the start poses is a side of the mate fixed in that occurrence, and the travel is the offset of A's point from it along its direction. Likewise for B. A pair without a direction (a point, a sphere) is `Mate.Unsupported`.

### Cases: the mechanical mates

**Hinge** (axes A, B; planes A2, B2; optionally the planar faces or planes A3 of A and B3 of B across the axis, for limits): concentric A, B and coincident A2, B2, each with its alignment (the mate's for the axes, the hinge's own for the planes; Alignment and side); with limits, the angle between the directions of A3 and B3 as they are stays within them, as an angle mate with limits. The references give the zero of the angle, so nothing is stored for it. A flip of the angle's pair would only mirror the limits, which the user gives, so it has none. A2 in another occurrence than A, B2 than B, A3 than A, B3 than B: `Mate.SidesMixed`. Rows: 4 + 3 + the limit, 1 degree of freedom left where the planes lie across the axes.

**Slot** (pin A: a cylinder's axis, a line or a point; the slot's two end faces B and B2, cylinders of equal radius with parallel axes in one occurrence): the slot is the frame on B's axis with its axis along the end axes and its first direction across toward B2's axis, at the length L between the axes. The pin's axis is parallel to the end axes (the turn onto the slot's axis, 2 rows, with alignment) and lies in the plane through them (its offset along the slot's second direction across, 1 row; a point pin: this row alone), at the position s along the slot (its offset along the first direction across): free, 0 ≤ s ≤ L as a limit; a distance s = d; a share s = p·L, p in [0, 1], centred being the share ½. Ends that are not cylinders, whose radii differ beyond the sum of their tolerances, or whose axes are not parallel within the linear resolution over the lever or coincide within it: `Mate.NotASlot`; B2 in another occurrence than B: `Mate.SidesMixed`.

**Cam** (follower A: a point, a sphere or a cylinder; cam B: faces of B, smooth across their edges, in one occurrence): the follower is tangent to the cam, by the row of the tangent table for a surface: its core (the point, the centre, the axis) lies at side · r from the cam at its foot along the normal there (side chosen at creation, outside first). The cam is a chain of faces, each face its surface over its box whatever kind the surface is, so that the foot follows the follower from one face to the next (The branch of a measure, Feet). One row for every follower: touching takes one degree of freedom, whatever touches. A cylinder along a cam made by extrusion along its axis touches along a line: the row holds its distance, and its tilt toward the cam is held by the mates that carry the roller (its arm or slide), as a line along a ruling has no nearer place to turn the contact to. A plane as the follower is not built (section Not part of this design).

**Gear** (axes A, B: cylinders, circles or lines; ratio q > 0; reverse): A turns q times as far as B, in the opposite sense about aligned axes, in the same sense with reverse: Δτ_A = −q · Δτ_B (or +q), B's turn taken about its axis times the alignment. Each turn is measured about its own axis from the line of centres, so that the relation is that of meshing teeth also when a carrier moves both axes (planetary gears). The line of centres is decided at the start of each solve and kept through it:

| The axes at the start of the solve | The line of centres |
|---|---|
| Not parallel: \|d_A × d_B\| · lever beyond `LINEAR_RESOLUTION` (bevel gears) | the common normal's direction d_A × d_B |
| Parallel, apart: the offset of B's axis from A's across d_A longer than `LINEAR_RESOLUTION` | that offset |
| Coaxial: the offset within `LINEAR_RESOLUTION` | none exists; for each turn the direction across its own axis fixed in its element, where it lies at the start, held fixed in the assembly for the solve |

Only changes of the turns enter the equation, and every reference fixed for the solve gives the same changes, so none is stored. 1 row.

**Rack and pinion** (pinion A: an axis; rack B: a line, the direction of travel; distance per revolution L > 0 mm, the pitch circumference; reverse): the pinion's turn about its axis, from the rack's direction, and the rack's travel, the offset of its point from the pinion's axis point along its direction, relate as Δs_B = L · Δτ_A / 2π: a turn of the pinion about its axis by the right hand moves the rack along its direction; with reverse the other way. 1 row.

**Screw** (A, B: axes; pitch p > 0 mm per revolution; reverse for a left-hand thread): A's travel along B's axis relative to B (the offset of A's point from B's point along B's axis) and A's turn about B's axis relative to B (from the direction across fixed in B's element to the one fixed in A's) relate as Δs = p · Δτ / 2π, right-handed, −p with reverse. 1 row. The screw couples motion only; concentricity is a mate of its own, as in the earlier application.

**Universal joint** (shafts A, B: axes): the pins of the cross, y_A fixed in A across A's shaft and y_B fixed in B across B's shaft, stay perpendicular: the angle between them is π/2 (1 row, times the lever). The pins are chosen when the mate is added: y_A across both shafts (d_A × d_B), y_B across B's shaft and y_A (d_B × y_A); where the shafts are parallel then (`is_parallel_within` over the lever with `LINEAR_RESOLUTION`), y_A is the axis of A's definition frame least parallel to d_A, made perpendicular to it. They are stored in the coordinates of the shafts' definitions (Definition): the shafts give the axes only, and the angle of the cross in each yoke decides the joint's ratio, which varies over a turn. Chosen again at every solve, the pins would stand in the same place relative to the shafts at every start, and the output would turn with the constant ratio cos β of that place: another mechanism. The centre of the joint is held by other mates.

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
| Path | point a; path b (a chain: several references) | where along: free / distance (mm) / share (0 to 1) | — |
| LinearCoupler | lines a, b; reference occurrences | q ≠ 0 | — |
| Hinge | axes a, b; planes a2, b2; optional angle references a3, b3 | the alignment of the planes (the mate's alignment is the axes'); limits on the angle of a3 and b3 (rad, in [0, π]) | — |
| Slot | pin a; ends b, b2 | where along, as the path's: free / distance (mm) / share (centred: ½) | — |
| Cam | follower a; cam b and its further faces | side (outside / inside) | — |
| Gear | axes a, b | q > 0; reverse | — |
| RackPinion | pinion a; rack b | L > 0, mm; reverse | — |
| Screw | a, b | p > 0, mm; reverse | — |
| UniversalJoint | shafts a, b | — | pins y_A, y_B |

In the file a mate is `{ "name", "kind", "a": {"path"?: [name, …], "reference"?: {…}, "base"?: {…}}, "b": …, <parameters>, "alignment"?, "side"?, "limits"?, "suppressed"? }`, the variants by their names, as in the part file. The parameters and further references of each kind, and no others: distance `"distance"`; angle `"angle"`; lock `"relative"`; symmetric `"plane"`; width `"a2"?`, `"b2"`; profile centre `"offset"`; path `"further"?: [side, …]` and `"along"?: {"distance": mm} | {"share": s}` (anywhere where none); linear coupler `"ratio"`, `"aReference"?`, `"bReference"?` (the assembly where none); hinge `"a2"`, `"b2"`, `"a3"?`, `"b3"?` (both or neither), `"planes"?` (the alignment of the planes); slot `"b2"`, `"along"?`; cam `"further"?`; gear `"ratio"`, `"reverse"?`; rack and pinion `"perRevolution"`, `"reverse"?`; screw `"pitch"`, `"reverse"?`; universal joint `"pins"`: [[x, y, z], [x, y, z]]; each further reference is a side like `"a"`. a side with a path and a reference is an object of an occurrence, with a path alone the occurrence as a whole, with a path and a base a base object of a component, with a base alone one of the assembly. A side, a parameter or a limit that breaks this (two of reference and base, a distance on an angle, reversed limits) is a format error of the file. Angles are stored in radians, lengths in mm. The values fixed when a mate is added (the lock's relative pose, the pins of a universal joint) are file data: written by the kernel when the mate is added or edited and read back exactly. No solve writes into a mate.

## Algorithm

### The solve

1. **Collect.** The free components in the order of the assembly; for each, its stored pose P and lever ℓ. The turns and travels of the coupled mates and the feet of the followers at the stored poses, which name the branch of their measures and are no unknowns (The branch of a measure).
2. **Elements.** Resolve each reference ([assemblies.md](assemblies.md), `OccurrenceReference::resolve`) and reduce it to its element in the definition's coordinates. An assembly keeps its last solution with the revisions of itself and of every definition it reaches; the regeneration solves an assembly again only when one of them changed (any change of a component's pose, a mate or a part it places changes one), and then reduces the references anew. A cache of the elements per definition revision, so that a solve after a pose change only moves elements, is an optimization not built yet: the reduction costs one resolution and one shape per reference, small beside the solve.
3. **Unknowns.** For a free component, x = (t, ℓ·ω) ∈ ℝ⁶: the pose at x is P(x) = translate(t) ∘ rotate(exp(ω)) about the centre c of the component's box at the stored pose ∘ P. At x = 0 it is the stored pose. The exponential chart is regular for |ω| < 2π, and the nearest pose has |ω| ≤ π, so a solve never meets its singularity. Every unknown is in mm, and weight 1 is the motion of a point of the component.
4. **Residuals and Jacobian.** Per mate its rows (case tables), with the analytic Jacobian: a point q of a component moves by dq = dt + dω × (q − c) at x = 0 and by the Jacobian of the exponential map elsewhere. Derived poses (pattern instances, mirrors) are composed from their sources, and their Jacobians by the chain rule. A turn is taken on the branch nearest its value at the start, and a foot is followed from its foot at the start: the foot found at one evaluation is the start of the search at the next within the solve (The branch of a measure).
5. **Blocks.** The components connected through mates among free components (a mate of more than two sides connects all of them: section Mates of more than two sides) (a mate to a fixed component couples nothing; a mate on a pattern instance or a mirrored component couples its seed and carriers) form the independent blocks, found by `DisjointSets` over the members of each mate. Each block is solved alone; blocks are ordered by their smallest component index and the result of each does not depend on the others.
6. **Solve each block.** `GaussNewton::solve(residuals, start = 0, anchor = 0, weights = 1, target = MATE_TARGET, accepted = MATE_RESOLUTION)`. Its restore phase finds a solution, its slide phase the one nearest the anchor in the weighted norm, which is the principle's least motion; "for a start that is solved and equal to anchor, nothing moves". A solution is then refined to the rounding of the model, `GaussNewton::refine(residuals, x, weights, MODEL_SPACING)`: the next solve starts from the poses found, and a coupling relates the motions from there, so the residual a solve leaves in a coupling's row becomes the phase of the next (The branch of a measure, Many frames). A row that measures places is measured again by the next solve and would need no refinement; refining every block is one rule, and its cost is one or two evaluations per solve (Costs). Where J vanishes at the solution, no step is left and the solution stays at its target.
7. **Limits.** An active-set iteration around step 6: solve with the limits that are active (as equations at their bound); then every inactive limit whose measure lies beyond its range (`compare_with_tolerance` → `Less` than min or `Greater` than max) becomes active at that bound, and every active limit whose multiplier pulls the measure into its range is released. The multipliers come from the Jacobian at the solution: the λ with x = −Jᵀ λ in the least-squares sense (λ = −(J Jᵀ)⁺ J x, the stationarity of the least motion under the equations; least-norm where rows depend). All changes of a round are made at once, so the result does not depend on the order of the limits. The rounds end when a round changes nothing: the limits are settled. Changing several limits at once can also return to a set of active limits it had before, and would then repeat for ever; the sets of the rounds are kept, and a set that comes a second time ends the rounds with `Mate.LimitsUnsettled`. So do more than `LIMIT_ROUNDS` rounds, twice the number of limits of the block plus one: each limit activated once and released once and the round that finds nothing to change, which is what a motion that runs into its stops needs. That number is a budget, not a bound of the method (the sets of k limits number up to 3ᵏ); a block that exceeds it is reported instead of searched further, and keeps its stored poses like a block in conflict.
8. **Analysis** (section Degrees of freedom).
9. **Result.** For every block that solved: the new stored poses; nothing is written into the mates. A block in conflict keeps its stored poses; its mates are marked. The session stores the result in the new step of the history.

### Mates of more than two sides

A mate has a side per occurrence it reads: two for the standard kinds, three for the symmetric (A, B and the occurrence of the plane), up to four for the linear coupler (A, B and their reference occurrences). The second references of a width and the chain of a path lie in the occurrences of the first references (`Mate.SidesMixed` otherwise) and are reduced with them to one element of that side: the mid-plane of a groove or a tab, the chain. Each side is its element in the coordinates of the member it lies in, as for two sides.

A term of a mate measures between two operands. An operand is a side, or a side mirrored in the plane of another side (the symmetric: B against A mirrored in Π). A coupled term is the sum of measures with factors, held at a value (a gear: q·Δτ_A + Δτ_B = 0). The gradient of an operand by the twists of the sides is the chain rule: a side's own twist; a mirrored side's from the side's twist by the adjoint of the reflection and from the plane's twist by its conjugation (`TwistMap`, as a mirrored component follows its mirror). The rows of a mate are its terms' rows; the blocks, the degrees of freedom, redundancy and conflict read only the rows of each mate and the columns of each component, so they say for a mate of n sides what they say for one of two: a mate is redundant where its rows add nothing to the rank, in conflict where its rows carry a residual no motion removes.

### Degrees of freedom

At the solution of each block, from the Jacobian J (rows: equations and active limits; columns: the block's unknowns):

- The null space of J (`Matrix::freedom`, with the threshold the sketch's analysis uses, `ANALYSIS_RATIO`: a component that can go by a millimetre, or turn by a millimetre at its lever, while no mate is off by more than the constraint resolution, is free; no scale is taken from the block, so mates elsewhere in it do not change the count). The degrees of freedom of a component are the rank of the null-space basis restricted to the component's six columns: the number of independent ways it can still move, others moving along.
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
| Rank of J | a change of the residuals per length of the way of an unknown, no row longer than 1 | `ANALYSIS_RATIO`, as the sketch | free |
| The wrap of a turn into (−π, π] | exact (`compare_exact`, the range of a wrapped angle is exact) | — | — |

The solver's target is `CONSTRAINT_TARGET` = `CONSTRAINT_RESOLUTION` / `TARGET_DIVISOR`, today's `SKETCH_TARGET`. The resolution and the target of the sketch and of the mates have one derivation (a solved position lies within the linear resolution, and the solver aims a margin below what counts as solved) and `GaussNewton` is tuned to that target. So there is one pair of constants for every constraint solve: the sketch's two are renamed, and no second pair is defined beside them, which would have to be kept equal by hand. `DRAG_WEIGHT` is the weight of the grab point: the sketch's weight of a dragged point (`pm_sketch::DRAG_WEIGHT`), which moves into `pm-numerics` so that both solves use one constant.

### Determinism

The unknowns are ordered as the components of the assembly, the rows as the mates in the order of the assembly's list; `GaussNewton` and the QR are deterministic; trigonometry from `pm-numerics`; no `HashMap` is iterated. The least-motion solution is unique, so a different order of the mates (a file written in another order) gives the same poses within `CONSTRAINT_TARGET`, not bit for bit; a file opened twice gives the same bits.

### New functions in lower crates

- `pm-numerics`: the exponential map of a rotation vector and its Jacobian (closed form; the series near 0 that avoids the cancellation of 1 − cos is tested against the closed form); the per-block null space and free directions now private in the sketch's analysis, with their threshold `ANALYSIS_RATIO`; the constants `CONSTRAINT_RESOLUTION` and `CONSTRAINT_TARGET` (the sketch's, renamed) and `DRAG_WEIGHT` (the sketch's, moved). The budget of the limits is a formula of the number of limits and has no constant. `GaussNewton::refine`, the restoring phase alone from a solution, to a floor below the target (The solve, step 6). For blocks of several hundred components, `GaussNewton` needs an order of the rows that keeps the envelope narrow (section Costs).
- `pm-analysis`: the area centroid of the region a planar face's outer loop bounds (profile centre), if no existing function gives it.
- `pm-geometric-algorithms`: the foot of a point on a curve from a start, beside the projection of `curve_distance`, and the common normal of a line or a plane with a surface from a start, beside `Surface::foot`; each only if no existing function gives it. Built: `PreparedCurve::feet`, every local minimum of the distance of a point along a curve (made public for the starts of the feet); the foot of a line on a surface is Newton on h(t) in `pm-assembly`'s module of feet, with `SurfaceDerivatives::foot_rate`.

## Contracts

`MateError`, codes with data (the api's convention: the path of variants, names to `objects`, numbers to `numbers`):

| Code | Data | When |
|---|---|---|
| `Mate.Unsupported` | mate (the two element kinds stay in the kernel's error: a code carries names and numbers only) | a pair outside the case tables |
| `Mate.SameOccurrence` | mate | both references in one rigid occurrence |
| `Mate.SidesMixed` | mate | a second reference of a width, a further piece of a path (and of a hinge or a slot) in another occurrence than the first |
| `Mate.RadiiDiffer` | mate; r_a, r_b | coincident or symmetric round elements of different radii |
| `Mate.NotAGroove` | mate | width faces facing the same way |
| `Mate.NotASlot` | mate | slot ends not cylinders of equal radius with parallel axes apart |
| `Mate.NotPlanar` | mate | a profile centre of a face that is not planar |
| `Mate.NotAChain` | mate | the pieces of a path do not join end to end into one chain |
| `Mate.Conflict` | the mates in conflict; the largest residual | r⊥ above the resolution |
| `Mate.Unsolved` | the mates whose residuals stay above the resolution | the solver stopped above `accepted` without a proven conflict |
| `Mate.LimitsUnsettled` | the limited mates of the block | the active set came back to a set it had, or used up its rounds |
| `Mate.FootLost` | mate | a follower whose foot leaves the chain where the chain does not continue, or whose local search or length does not converge |
| `Mate.FootAmbiguous` | mate | the start gives no foot: no isolated nearest foot, or two branches with equal motion and different poses (The branch of a measure) |
| `Parameter.DistanceNegative`, `AngleOutOfRange`, `LimitsReversed`, `RatioNotPositive` (a gear's ratio), `PitchNotPositive` (a screw's pitch, a rack's distance per revolution), `ShareOutOfRange`, `CouplerRatioZero` | mate; the value; the range | on add or edit |
| `Parameter.MateMalformed` | mate | a whole occurrence as the reference of a kind that relates objects, or the name of an edited mate that names no mate |
| `Reference.*` | mate; path; name | from the resolution of a reference |

Preconditions (violated = bug): the residuals are finite; a pose is rigid and proper; the unknowns of a block are its columns. A mate between two known occurrences is not an error: it holds or is in conflict. The earlier application's `MateFixed` (both sides fixed) therefore has no counterpart.

## Costs

Realistic: 300 components, 900 mates. Most components are fastened to one or two others or to a fixed base, so blocks are small: the mechanisms (5 to 30 components) and the fasteners on them. The worst case is one block of all.

| Step | Cost |
|---|---|
| Elements | one resolution per reference per definition revision, O(log n) by name, plus the shape of the face (O(1) for an analytic surface) |
| Residuals and Jacobian | O(rows) per evaluation; no allocation inside (preallocated per block) |
| One step of `GaussNewton` | O(m·n + m²·z + m³) for a block of m rows and n unknowns with z entries of J that are not zero per row (at most 12, the unknowns of the two components of a mate, 18 with a reference occurrence), the last term only within the envelope of J W⁻¹ Jᵀ: a mechanism of 20 components (120 unknowns) at most about 10⁶ operations, well below a millisecond |
| Open of a solved file | one residual evaluation per block (nothing moves) and the analysis: a QR per block, O(m·n²) |
| Drag frame | only the mechanism (components with degrees of freedom left, connected to the dragged one): typically under 30 components, a few steps of under a millisecond; at 60 frames per second the solve is a small part of the frame |
| Limits | a solve per round of the active set; rounds are few (the corpus has 2 limited mates) |

Measured (the cost test of `pm-assembly`, on the development machine, optimized build): 50 components and 100 mates in 10 independent mechanisms of a fixed base and four sliding blocks each. The first solve, which moves every free component, takes about 3.5 ms; a solve that finds every mate holding about 2 ms; a drag frame of the top of one stack about 1.9 ms (median of 30 frames, the slowest 3.1 ms). A frame is far below the 16 ms of a frame at 60 frames per second, so the cache of the elements per definition revision (The solve, step 2) is not needed for such an assembly and is not built. The box of a part, from which the lever of its turns comes, is kept with what the part built (`Built`): on a part with many curved Faces it costs more than the solve. The refinement of every solve to the rounding of the model (The solve, step 6) costs one or two evaluations and steps per block: four runs each, with it and without it, gave a first solve of 1.8 to 3.0 ms against 1.5 to 2.5 ms, a solve that finds every mate holding 1.3 to 1.9 ms against 1.3 to 2.3 ms and a drag frame of 1.4 to 2.1 ms against 1.3 to 2.1 ms (medians), within the scatter of the machine except the first solve, about a sixth more.

**How many steps a move takes.** A move of a component by a typed pose or a drag weighs its unknowns by `DRAG_WEIGHT`, and the solve is two or three restoring steps and a slide or two. That holds only while a slide leads along the solutions: the damping of the step keeps back a share of what the mates hold, about 10⁻⁶ of the pull on the heavy unknowns, which for a pull of more than some hundredths of a millimetre is longer than `MATE_TARGET`. A slide with that rest runs off the solutions and is restored, shrunk and tried again, up to 30 times each. `GaussNewton` therefore takes the held part off until what a pass takes is below the target. The tests count the steps (a planetary gear turned by its sun: at most 12 per move). Measured on 2026-12-23 on one thread: a joint of 46 components and 26 mates (a planetary gear with its motor and flange), the sun turned by 3° per move, took 1,419 steps of the solver and 1.9 s per move before, and takes 3 steps and 2.0 ms.

A block of several hundred components makes the decomposition cost seconds. J W⁻¹ Jᵀ is sparse by the mate graph (rows share entries only through a common component); the products use that, the decomposition only as far as the order of the mates keeps its envelope narrow. A bandwidth-reducing order would solve it in O(m·b²) for bandwidth b. It is an optimization: it gives the result of the given order within `CONSTRAINT_TARGET` and is tested against it. It is built when an assembly with such a block is measured; the corpus' largest assembly has 100 components.

## UI

- **Mate page.** The kinds in three groups as in the earlier application (`MATE_GROUPS`): Standard (coincident, parallel, perpendicular, tangent, concentric, lock, distance, angle), Advanced (profile centre, symmetric, width, path, linear coupler; minimum and maximum on distance and angle), Mechanical (cam, slot, hinge, gear, rack and pinion, screw, universal joint). One selection box per role of the kind (table in Definition; the earlier `MATE_REFS`): a role takes faces, edges and vertices of components and the base planes, a role of a lock and the reference occurrences of a linear coupler take components as a whole (a pick on a face takes its component), and the pieces of a path and the faces of a cam are one box of several, one picked again taken out. A pick goes into the active box; afterwards the first required box that is still empty becomes active, else the box stays active, so that a pick then replaces what it holds (adds a piece, in the box of a path). An optional box (the second face of a tab, the reference occurrences, the stops of a hinge) is filled only where the user makes it active. A hinge takes its stops where both boxes hold one and none where both are empty; with one of them the page has no mate to preview, and the limits of its angle are offered only with both stops. When two references are selected, the page asks the kernel which kinds the pair supports (`MateKinds`, section Drag) and offers those, in its own order. The kind on the page stays where the pair supports it, else it becomes the kind the kernel names first for the pair, with its alignment, side and limits reset as on a change of the kind. A reference can be taken out of its box (the box then takes the next pick); while a reference is missing, every kind is offered, so that a lock between whole components can become another kind once faces are picked. Fields: distance and angle with units, flip (alignment), outside/inside, minimum and maximum, ratio (the number itself: teeth of B over teeth of A for a gear), reverse, pitch, distance per revolution, where along a slot and a path (free, a distance from its start or first end, a share of its length; centred is the share ½), the alignment of a hinge's planes. A universal joint has no field: its pins are taken when it is added. The preview is `PreviewMate`; OK adds the mate.
- **Mates are a module** of the registry like a feature; the frame knows no kind.
- **Tree.** The folder Mates and the mates under each component, with markers for conflict, lost reference, suppressed; a click selects the mate, and the view shows the components it relates as selected (the view emphasizes components, not faces of occurrences). A component shows `(-)` while it has degrees of freedom (the count in its tip), `(+)` while it is in a block in conflict, `(f)` fixed, nothing when fully defined.
- **Drag.** Dragging a component with the left button drags it (`Drag`); a free component without mates follows the pointer. The degrees of freedom are shown in the tip of the component's marker in the tree, and in the status bar while it is the one component selected (fully defined where none is left).
- **Picking in the 3D view.** The view picks the faces of components, and where a page asks for them their edges and vertices (`placementEdge`, `placementVertex`), each answered with the component's placement and the object's kind and name in its definition; a vertex before an edge before a face, an edge or a vertex only where no face of a component lies in front of it. The page names a reference by the kind of its object, which the meshes of the component's definition give.
- **Built so far.** The page offers every kind in its group, the kinds of the group of its kind in one list, with the boxes of the kind's roles and its values. Every kind has its own icon, drawn from the sketch relation of the nearest meaning with its lines as the parts (the rule and the table of the kinds in [ui/icons.md](ui/icons.md), section Mates).
- **i18n keys** (the earlier application's `mate.*` keys are the source for English and German): `mate.group.standard`, `mate.group.advanced`, `mate.group.mechanical`; `mate.kind.<kind>` and `mate.tip.<kind>` for coincident, parallel, perpendicular, tangent, concentric, lock, distance, angle, profileCentre, symmetric, width, path, linearCoupler, cam, slot, hinge, gear, rackPinion, screw, universalJoint; `mate.group` (the label of the choice of the group); `mate.ref.a`, `mate.ref.b`, `mate.ref.a2`, `mate.ref.b2`, `mate.ref.plane`, `mate.ref.tab`, `mate.ref.groove`, `mate.ref.point`, `mate.ref.path`, `mate.ref.aReference`, `mate.ref.bReference`, `mate.ref.axisA`, `mate.ref.axisB`, `mate.ref.planeA`, `mate.ref.planeB`, `mate.ref.stopA`, `mate.ref.stopB` (the hinge), `mate.ref.pin`, `mate.ref.slot`, `mate.ref.slotEnd`, `mate.ref.follower`, `mate.ref.cam`, `mate.ref.pinion`, `mate.ref.rack`, `mate.ref.shaftA`, `mate.ref.shaftB`; `mate.refHint`, `mate.refHintLock`, `mate.refHintPath`, `mate.refHintCam`, `mate.refHintOccurrence` (what an empty box asks for); `asm.onFace`, `asm.onEdge`, `asm.onVertex`, `asm.onObject` (a reference by the kind of its object); `mate.flip`, `mate.alignment.aligned`, `mate.alignment.antiAligned`, `mate.tangent.outside`, `mate.tangent.inside`, `mate.distance`, `mate.angle`, `mate.offset`, `mate.limit`, `mate.min`, `mate.max`, `mate.ratio`, `mate.reverse`, `mate.pitch`, `mate.perRev`, `mate.planes`, `mate.mode`, `mate.mode.free`, `mate.mode.distance`, `mate.mode.slotDistance`, `mate.mode.share`, `mate.share`; `mate.state.holds`, `mate.state.redundant`, `mate.state.conflict`, `mate.state.lost`, `mate.state.suppressed`; `component.dof` (the count); `error.Mate.<code>` and `error.Parameter.<code>` for the codes above.

## Translation of old files

An old `mate` feature becomes a mate of the assembly it belongs to (a screw two), by the module `assembly` of the translator, whose documentation holds the table of every old kind and field. The rule: **an old mate becomes the mate of this kernel whose equations on the elements of this kernel are the old equations, and it is translated only where it holds at the translated poses.**

**References.** A reference of an old mate names a face of a component by its old name with a mark per level of nesting (`F2.C1@F1.1@F2.1`: the face `F2.C1` of the part of the insert F1 inside the assembly of the insert F2), an edge or a vertex by the faces around it and a point, a standard plane, or a world axis. The marks decode to the occurrence path ([assemblies.md](assemblies.md)); the object in the definition at the end of the path is the one at the located point of the reference, carried into the coordinates of the definition. The located points of a mate lie where the old regeneration resolved its references, before the mate moved anything, so the located block of the mate gives the placement there of every component its references lie in (`placed`); a point in the definition is the inverse of that placement applied to the located point. Of a face name with several pieces the old mate took the first piece, which is the first of the located points. A standard plane is the base plane of the assembly in its plane (front Top, top Front, right Right), a world axis the base axis.

**Kinds.** The old mates related a round face (a cylinder, a cone, a torus, a face of revolution) by its axis and took a circular edge in the form of the other side (`paired`: its plane with a plane, its centre with a point, its axis otherwise). The mates of this kernel take a circle in the same way, and relate a round face by its surface in a coincident and a tangent, by its core in a concentric and a distance. So:

| Old | New |
|---|---|
| `coincident` where the old pairing gives two axes, or a point and an axis | concentric: the axes coincide, the point lies on the axis |
| `coincident` of the axis of a round face and a plane | distance 0: the axis lies in the plane |
| `coincident` otherwise (two planes, a point and a plane, two points) | coincident |
| `concentric`, `parallel`, `perpendicular`, `tangent` | the same kind |
| `distance` with `distance` | distance |
| `angle` with `angle` (degrees) | angle in radians; with both `min` and `max`, the limits in radians |
| `lock` | lock of the two occurrences as a whole; the relative pose from the translated poses, where the old lock held |
| `width` (with `a2` a tab of two faces) | width, centred |
| `gear` | gear: the ratio \|q\| and reverse where q < 0, of the signed ratio q the old mate held (`applied.held.q`: its `ratio`, or the ratio of the radii where it has none, negated by `flip`) |
| `screw` with `pitch` | concentric and screw: the old screw also held the axes in line, which this kernel leaves to a concentric; the pitch \|p\|, reverse where `flip` and the sign of `pitch` make a left-hand thread |
| `symmetric`, `slot`, `path`, `cam`, `profileCenter`, `hinge`, `rackPinion`, `linearCoupler`, `universalJoint` | not translated yet: no file of the corpus or of the download folder has one; the module documentation names what each needs |
| `min` and `max` on another kind than an angle between two planes | not translated yet: the limits of an old distance, and those of an angle between directions this kernel may give the other way (below), need the old directions |
| a mate that did nothing in the old assembly: suppressed, or failed by the old regeneration | a suppressed mate; where its references do not resolve (the old part had no face of the name), nothing, with a note |

**Alignment and side.** The old `sign` (`applied.sign`) says which way the two directions the mate relates pointed, and `flip` chose it. It carries over where the directions of both elements are the old ones in this kernel: the outward normals of planar faces and the normals of the base planes, of which the old top plane's (+Y) runs against Front's (−Y) and turns the sign. A line and the axis of a round face may run the other way here than in the earlier kernel, which the file does not tell; there, and for the side of a distance or a tangency, the alignment and the side are chosen as for a mate the user adds: the one under which the mate is nearer to holding at the stored poses, which are the old final placements where the old mate held. The old mate was applied with its sides swapped where its first reference was of a fixed component (`applied.swapped`), only for the kinds that mean the same so; the translation keeps the sides of the file.

**The check.** The translated poses are the old final placements, so every mate holds at them and the solve moves nothing. The translation adds each mate in the order of the file and solves the assembly: where the solve moves a component beyond the constraint resolution or does not find the new mate holding or redundant, the mate is not the old one, and the translation of the assembly stops before it ([assemblies.md](assemblies.md)). The earlier application computed the degrees of freedom of its components for its tree and stored none, so they are not compared.

Old error codes: `mateConflict` → `Mate.Conflict`; `mateFixed` → none (above); `mateGeometry` → `Mate.Unsupported` or the specific geometric code; `mateSameBody` → `Mate.SameOccurrence`; `mateSides` → `Mate.SidesMixed`.

## Tests

Unit tests per public function:

- Elements: each shape kind of `AnalysisWorld::shape` to its element; a circle in each of its forms against the other side's kind.
- Rows of each kind and each pair of the case tables: the residual is 0 at a constructed solution and grows linearly away from it; the analytic Jacobian against central differences; the number of degrees of freedom the pair takes is the number of its rows (a cam takes one for every kind of follower); each pair outside the tables gives `Unsupported`.
- Special cases against the general case: a distance just above 0 converges to the poses of coincident as it goes to 0; an angle near 0 to the poses of parallel; the series of the exponential map against the closed form; the drag with fully defined components known against the full solve; the correction from the entries that are not zero against the one from all.
- The branch of a measure, each case of its tables: a coupling holds at every start (a mate added, a file opened, a mate unsuppressed after one side was turned: the new phase kept; a pose typed for a fixed component: the partner stays); a pose typed for a free component turns its partner by the ratio of the change within half a turn; a drag frame by frame through three turns takes the partner through three times the ratio, its turn against the exact value with the drift per frame reported; an assembly saved after such a drag opens to its stored poses; a foot is the nearest at the start and is followed from there; two equally near feet are solved as branches and the least motion decides, a tie with different poses is `FootAmbiguous`, a follower at the centre of a circular path is `FootAmbiguous`; a foot crosses from one piece of a chain to the next and from one face of a cam to the next; a point follower stops at the end of an open path.
- Least motion counts the components only: two wheels of equal lever coupled by a gear of ratio 1, one of them forced to turn by a mate, share the motion as two wheels coupled by a lock of their turns would, and a follower's sliding along its path costs nothing beyond the motion of the components.
- The solve: a free cube with one coincident moves only along the normal, by the distance (least motion); a component already satisfying its mates does not move (bit for bit); the same assembly with its mates permuted gives the same poses within `CONSTRAINT_TARGET`; independent blocks solve as they would alone.
- Degrees of freedom of the standard joints: coincident planes 3, concentric cylinders 2, concentric and coincident (a hinge) 1, a slider (two coincident planes and a parallel) 1, a ball (concentric spheres) 3, lock 0.
- Redundancy and conflict: two coincident mates on the same planes are redundant and allowed; distance 10 and distance 20 between the same planes are in conflict and both reported; a conflict in one block leaves another block solved.
- Limits: inactive inside the range; active at the bound crossed; released when the pull reverses; the order of limits does not change the result; a constructed block whose active set repeats is reported `LimitsUnsettled` and keeps its poses.
- Coupled mates: a rack travels by its distance per revolution, the other way reversed; a gear on a moving carrier (a planetary stage about a fixed sun) turns the planet by 1 + R_sun/R_planet times the carrier; screw direction for right- and left-hand; a gear's ratio edited moves nothing and relates the next motion by the new ratio; universal joint with shafts at an angle β: the output turn against the closed form tan φ_out = cos β · tan φ_in, both turns from the places of the pins at the start (the input's pin across both shafts), and the output in the input's quadrant; the refinement of a solve to the floor against a solve stopped at its target, and a start below the floor kept.
- Drag: a hinged arm follows the pointer around its axis; a slider along its line; a free component without mates moves with the pointer.
- Mates of more than two sides: the existing tests of the two-sided kinds unchanged; a symmetric mate with the plane on a free component moves the plane's component as well; the degrees of freedom, redundancy and conflict of a symmetric and a linear coupler as for two sides; the Jacobian of a mirrored operand against central differences.
- File: a mate of each kind round-trips; the values fixed when a mate is added are read back bit for bit.

Assembly tests: the five translated assemblies open with every mate holding and no motion; dragging the joystick's stick moves the gimbal and the pots by their mates; the gearmotor's gear train turns by its ratios.

## State of the implementation

Built: the exponential map of a rotation vector, its Jacobian and the logarithm (`pm-numerics`); one pair of constants and one null-space analysis for the sketch and the mates; the elements of every reference; the measures and the rows of the standard kinds (coincident, concentric, parallel, perpendicular, tangent, distance, angle with limits, lock) with their analytic gradients; the solve with least motion, blocks, limits, conflicts, redundancy and degrees of freedom; in the assembly the list of mates, the file, the solve at the end of every regeneration, Move Component by the mates, the drag and the deletion with or without mates; in the session and the protocol the requests and replies of section Drag (with the kinds a pair supports) and the states of components and mates; in the UI the page of the standard kinds with its preview and the kinds of its pair, the tree, the drag, Delete with Mates, Suppress and Unsuppress.

Built with the advanced kinds: the mates of more than two sides (sides, operands mirrored in a plane, coupled terms); the symmetric mate, the width, the profile centre, the path and the linear coupler with their rows and the codes they raise (`Mate.SidesMixed`, `NotAGroove`, `NotPlanar`, `NotAChain`, `FootLost`, `FootAmbiguous`; `Parameter.ShareOutOfRange`, `CouplerRatioZero`); the travels of a linear coupler from the start of the solve; the foot of a path's point, nearest at the start and followed across the pieces of the chain, with the branches of equally near feet and the end of an open path as a limit; through the file, the session, the protocol and the page, with the picking of edges and vertices of components.

Built with the mechanical kinds: one rule for every foot (`foot`: the targets as chains of curves or of faces, the followers as points or lines, the starts and the follow across joints, rims and seams), which the free surfaces and curves of the standard tables, the path and the cam share; the turns and travels of a coupling from the poses its solve starts from (`Measure::Spin` with the reference of each kind, `Measure::Travel`); the hinge, the slot, the cam, the gear, the rack and pinion, the screw and the universal joint with their rows, their completion (the alignment of the hinge's planes, the pins of the universal joint) and the codes they raise (`Mate.NotASlot`; `Parameter.RatioNotPositive`, `PitchNotPositive`); the refinement of every solve to the rounding of the model, so that couplings do not drift over the frames of a drag; through the file, the session, the protocol and the page, with the group Mechanical and an icon of each mechanical kind.

Built last: an icon of its own for every kind, drawn from the sketch relation of the nearest meaning ([ui/icons.md](ui/icons.md), section Mates); the degrees of freedom of the one component selected in the status bar; the end-to-end tests of a corner of a box on a path of two edges picked into the one box of the path, and of a gear between the rims of two pins on one axis, whose lower pin turns by the ratio while the upper is dragged through more than a turn.

The cache of elements per definition revision (The solve, step 2) is an optimization the measured costs do not call for (Costs) and is not built.

Built with the translation of old files (Translation of old files; the module `mates` of the assembly translation in `pm-fwpart`): the decoding of old face names to occurrence paths, the face of the definition at the located point carried into its coordinates, the base planes for the old standard planes, the kinds coincident (by the old pairing), concentric, parallel, perpendicular, tangent, distance, angle (with limits between planes), lock, width, gear and screw, the alignment from the old sign between planes, and the check that each mate holds at the old placements. The locator records the pre-mate pose of each referenced member by its full key, including pattern instances ([assemblies.md](assemblies.md#translation-of-old-files)). The flange coupling and stepper motor retain all 8 and 22 mates respectively after translation, a native save and reopen, and edits to their pattern counts.

Not built yet:

- The kinds symmetric, slot, path, cam, profile centre, hinge, rack and pinion, linear coupler and universal joint of old files, the limits of an old distance and of an old angle between other elements than planes, and edges, vertices, world axes and sketch objects as references of old mates; no file of the corpus or of the download folder has one. The module documentation names what each needs.
- A width mate whose groove or tab spans two components. In `js-joystick` F92 the two groove Faces are on F55 and F59. [Resolution](../kernel/crates/assembly/src/solve.rs) requires the two Faces to belong to one member so the solver can form a mid-plane in its local frame. Assigning that plane to either grip loses the other grip's motion. The importer reports `Mate.SidesMixed`.

A possible extension for review would form the width mid-plane from both posed Faces at every evaluation. Its derivatives would depend on both members. For Faces on one member the result must agree with today's local mid-plane under every rigid motion. This would require changes to the operand representation, constraint evaluation and Jacobian, and tests for degeneracy, edits and degrees of freedom. A width could then read up to four members. Per constraint the extra work is constant, but it can connect formerly independent solver blocks. The current restriction remains in force.

## Not part of this design

- Each would be a parameter of its kind, not a new kind.
- **Collision during a drag** (stopping at contact, physical dynamics). It would build on [interference.md](interference.md).
- **Flexible sub-assemblies** ([assemblies.md](assemblies.md)): their mates would join the parent's solve as equations on the sub-assembly's components.
- **Mates in parts.** The earlier application also mated bodies of a part; no file of the corpus does. A part file with mates between bodies is `Unsupported` in translation; it would translate into Transform features with the old final motions.
- **Pairs outside the case tables** (tangent of a cone and a cylinder, of two tori, coincident of a torus with anything but a point) are `Unsupported`. Each would be a row of the tables by the core rule, added when a use needs it.
- **A plane as the follower of a cam or on a free surface.** The foot of a plane is where the target's normal is anti-parallel to the plane's: the least of the half squared distance over the two parameters of the plane. A plane touches a cam made by extrusion along a line (the extrusion) and a flat face over an area, so that this least value is flat along one direction of the plane and curved along the other: the search needs a Newton step restricted to the curved directions of a 2 × 2 matrix, which `Newton::minimum_from` has not. For a line the same search has one parameter, where flat means h′ within the linear resolution at once (The branch of a measure, Feet).
- **A bandwidth-reducing order of the rows in `GaussNewton`** is an optimization and is built when a measured assembly needs it (Costs).

## Open points

Nothing is left for a decision. What the draft asked is decided in the text: the sketch and the mates share one pair of constants ("Tolerances"); a gear's turns are measured from the line of centres and its ratio means "A turns q times as far as B", both as in the earlier application, whose files say so; the page takes the ratio itself, teeth of B over teeth of A ("UI"); a mate on a pattern instance acts on the seed by the chain rule, because refusing it would be a rule of its own ("Cases: what a mate's references may be").

## Links to add

- README.md, list of features: mates under the entry for assemblies.
- [assemblies.md](assemblies.md) links here (it does).
- The module documentation of the sketch's solver and analysis (`pm-sketch`): the constants and the null-space analysis it shares with the mates (sections Tolerances and Degrees of freedom).
