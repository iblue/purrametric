# Curves in space: 3D sketch, helix, bridge curve and spline editing

**Status:** signed off (2026-11-29), with the rows of a constraint in d dimensions and principle 6 (the corner always kept, two lines first). Built: the end of a spline on Escape (`48af06384`), increments 1.1 (`61e4edfe0`), 1.2 (`bb317f90e`), 1.3 (`083063c73`, `fe0233743`), 1.4.1 (`ba3a61868`), the main part of 1.4.2 of step 1 (principle 7 and the fixed curve, signed off 2026-11-29), 1.5.1 (`f144d70f8`), 1.5.2 (`119a6fd89`), 1.6.1 (`a6c56c43d`) the open point 3 of 1.4.2 (on a plane, principle 8, signed off 2026-11-30), step 2 (the helix), rows 3 and 4 of principle 5 (1.6.2), step 3 (the handles of a spline) 4.1 and 4.2 (the spline by control points and its edits in the kernel). Next: 4.3.

## Goal

The part can be built along curves that do not lie in a plane, and the user can shape a spline as well as in the previous application (`~/git/cad`):

1. **Spline editing in the sketch:** handles for the tangents at the ends (direction and magnitude), splines by control points, inserting and deleting fit points, continuity (G1, G2, G3) between the end of a spline and another curve, the curvature comb in the sketch.
2. **Bridge curve:** a curve that joins two curves with a chosen continuity and tension at each end, in the planar and in the 3D sketch; it follows its partners when they move.
3. **3D sketch:** points, lines, arcs (from a sketch fillet), splines through points and by control points, bridges, in space, with relations and dimensions, as paths and guides of sweep and loft and as axes.
4. **Helix:** a curve feature from a circle of a sketch (or a centre, a radius and an axis), by pitch and revolutions, height and revolutions or height and pitch, left- or right-handed, with a start angle, optionally tapered; a path of the sweep (threads, springs).
5. **Sweep along a path that does not lie in a plane:** what 3 and 4 need. Today every piece of a path lies in a plane (`SweepPath::directions`, each the normal of its plane).

## Principle

### 1. A sketch is planar or spatial by its unknowns, not by its model

There is one sketch: points, entities that refer to points, constraints, names, derivations, edits, history, solver and diagnosis (`pm-sketch`). Points already have three coordinates in the frame of the sketch. A **planar** sketch holds z = 0 for every point (z is no unknown, as now); a **spatial** sketch has x, y and z of every point as unknowns. Entities and constraints are written once, as conditions on vectors of d components (d = 2 or 3); in the planar sketch the z column does not exist, so the planar system stays exactly what it is.

What needs a plane exists only where there is one:

| Concept | Planar sketch | Spatial sketch |
|---|---|---|
| horizontal, vertical | along the x or y axis of the sketch | along x, y or z of the frame (`alongX/Y/Z` of the previous application) |
| the sign of a side, sense of rotation of an arc | taken from the plane, as now | an arc's plane is that of its three points; no side of a point relative to a line |
| circle, ellipse, polygon, rectangle, slot, text | as now | not present (an arc only from the sketch fillet, as in the previous application); a circle in space needs a plane of its own and is a later step |
| regions, profiles | as now | none; a spatial sketch yields paths and curves |
| on a plane | – | point or line on a plane of the model or on x = 0, y = 0, z = 0 of the frame |
| everything else (coincident, parallel, perpendicular, collinear, equal, midpoint, point on curve, tangent, distance, angle, radius, fix, G1–G3) | as now | the same condition, with the rows of the table below |

#### The rows of a constraint in d dimensions

Written naively in three components, the planar equations would not survive: a cross product of two directions in the plane has only a z component, so a 3D "parallel" would add two rows that vanish identically in the planar sketch, and the analysis of redundancy would report them. **A constraint's rows are the components of its condition in the space the sketch spans, d = 2 or 3:** a condition at a point (coincident, midpoint, fix, same centre) has d rows; a condition across a direction (parallel, a point on a line, along an axis, tangents parallel) has d − 1 rows, the components across the direction; a scalar condition (a distance, a length, a radius, perpendicular, an angle) has one. At d = 2 the one component across b is cross(a, b) / |b|, exactly today's formula, so the planar rows are today's.

**The basis across a direction is taken when the system is built**, as the signs are today: from the direction of the stored state, the two coordinate axes of the frame other than the one most aligned with it; the rows are those two components of a × b / |b|. It stays fixed during a solve, so the derivatives are exact and the tests against difference quotients hold. It holds as long as a solve does not turn the direction by more than about 45° toward the dropped axis; beyond that the solve fails as `NotConverged` instead of returning a wrong solution, and the next solve (from the moved state) takes the new basis.

| Constraint | Rows in the plane (now) | Rows in space |
|---|---|---|
| horizontal / vertical line | 1 (the coordinate across) | 2: along x / along y / along z of the frame, the two coordinates across |
| horizontal / vertical points | 1 | 2, as for the line |
| parallel | 1 | 2 |
| perpendicular | 1 | 1 |
| collinear | 2 (both points of b on the line of a) | 4 |
| tangent, line and arc at a common point | 1 (radius ⊥ line) | 2: radius ⊥ line, and the line in the plane of the arc |
| tangent, two arcs at a common point | 1 (centres and point on a line) | 2: the tangents at the point parallel |
| tangent anywhere (line and circle, two circles) | as now | – (no circles in space; an arc is tangent in space only at an end it shares, otherwise `PlanarOnly`) |
| G2, G3 of lines and arcs at a common point | as now (lines straight on, arcs one centre) | lines straight on: 2; arcs one centre (3) and one plane (1: the normal of b across the tangent of a), because in space two arcs about one centre through one point are tangent only in one plane |
| concentric | 2 | 3 (the same centre; arcs in different planes stay allowed) |
| equal length, equal radius | 1 | 1 |
| midpoint | 2 | 3 |
| symmetric about a line | 2 (midpoint on the line, a − b ⊥ line) | 3 (midpoint on the line: 2, ⊥: 1); the mirror in a line of space is the turn by 180° about it, the same as the mirror in the plane |
| point on a line | 1 | 2 |
| point on a circle or an arc | 1 (distance from the centre) | 2 (distance, and in the plane of the arc) |
| fix | 2 | 3 |
| distance of two points | 1 | 1 |
| distance of a point from a line | 1, signed, on its side | 1, unsigned: the length across the line; no side in space |
| distance of two lines | 2 (both ends of b at the distance, on one side) | 3: parallel (2) and one end of b at the unsigned distance (1) |
| distance in x / in y | 1 | 1, also in z |
| angle of two lines | 1, signed in the sense of rotation | 1, unsigned in [0, π] |
| radius, diameter, opening angle of an arc | 1 | 1 (the sense of the arc from start through mid to end, which also gives its plane) |
| on a plane (new) | – | 1 for a point, 2 for a line |
| implicit equations of an arc | 3 (start, mid and end equally far from the centre, mid equally far from start and end) | 4: also the centre in the plane of start, mid and end; the normal of the arc is (mid − start) × (end − start), ±z in the plane |
| held point of a derivation | 2 | 3 |

The planar rows stay exactly today's, with no change of results. The spatial sketch has no ellipses, circles, polygons, rectangles, slots or texts, so their equations exist only at d = 2.

The two stages of the derivatives (`quantity.rs`: quantities per entity, residuals per constraint) carry this: the quantities become vectors of d components, a planar point has no z gradient. The solver (`GaussNewton` in `pm-numerics`), the weights for dragging, the analysis of redundancy (QR) and the error enum stay one.

**Cost:** the rework of `quantity.rs`, `system.rs` and `constraint.rs` (about 2000 lines) to vectors of three components with the planar case as z = 0; `GRAD_CAPACITY` goes from 4 to 6 (a quantity of an arc depends on two points of three coordinates each), 104 instead of 72 bytes per quantity, still on the stack. The planar sketch must give bit-identical solutions before and after (test against the parts of the library).

### 2. Everything that shapes a curve is a point of the sketch

An entity refers to points instead of storing coordinates; this extends to every handle of a spline:

| Entity | Points | Curve |
|---|---|---|
| spline through fit points | the fit points; at each open end optionally a **handle point** H | interpolating cubic as now; the derivative at the start is D₀ = 3 · (H₀ − P₀), at the end D₁ = 3 · (P_n − H₁): H is where the second control point lies if the spline were one cubic Bézier span |
| spline by control points | the control points | B-spline of a chosen degree, clamped (open) or periodic (closed), uniform knots; knot insertion and degree elevation keep the shape |
| bridge | a spline by control points | see principle 4 |

Consequences, all from the one rule:
- Dragging a handle is dragging a point; the user changes direction and magnitude of the tangent at once.
- Tangency of the spline's end to a line is a `Parallel` or `Collinear` of the construction line from the end to its handle (a **leg**), and the magnitude is a dimension on the leg; no constraint of the spline of its own is needed for G1. The control polygon of a spline by control points is made of such legs, as in the previous application, so that ordinary relations hold it.
- G2 and G3 are constraints of their own (one equation per order in the plane, two in space: the components of the derivatives by arc length across the tangent, dimensionless), on the spline's end and another curve.
- **Split and trim:** the pieces of a spline keep the parameters of the original as now, and at a cut each piece gets a handle point; the two pieces at a cut get a constraint that keeps them smooth (G2 at their common point), as two pieces of a line get `Collinear` and two of an arc the same centre: the pieces stay on the same carrier.
- **Change from today:** the derivative at an end is no longer a stored vector that stays when the points move, but follows from the handle point, which stays where it is when the fit points move. The translator of the library converts once, at the import (H = P + D / 3). A file with stored derivatives is read the same way.

### 3. A helix is a line in the parameter plane of a cylinder or a cone

The geometry already has the exact helix: `Curve::Surface` of a straight `PCurve` on a `Surface::Cylinder` (the example in `pm-geometric-algorithms`). A tapered helix is the same line on a cone (radius linear in the height, constant pitch per turn). No new curve type; every algorithm that takes `Curve::Surface` takes the helix, and `fitted` gives its NURBS where one is needed.

The helix feature yields a **construction curve**: an object of its own with a name, in the state and not in the world, as the construction point is. The sweep, the pierce point of a sketch and Convert take it like an edge.

| Defined by | Given | Follows |
|---|---|---|
| pitch and revolutions | p, n | height = p · n |
| height and revolutions | h, n | p = h / n |
| height and pitch | h, p | n = h / p |
| taper angle α (optional, all three) | α | the cone with the half angle α through the circle; the radius at the end r + h · tan α must stay above the linear resolution, otherwise an error |

Left- or right-handed, the start angle from the x axis of the sketch, reversed (against the normal). A mirror flips the hand, as every motion with a negative determinant does.

**The helix in detail** (signed off 2026-11-30):

- **Feature:** `FeatureSpec::Helix { circle, size, taper, hand, start_angle, reverse }` with `size` one of `PitchRevolutions { pitch, revolutions }`, `HeightRevolutions { height, revolutions }`, `HeightPitch { height, pitch }` (the rows above), `taper` the signed half angle α (0 none, positive outward), `hand` right or left, `start_angle` φ. The token `Helix` names it (Helix 1).
- **The circle:** a reference to an entity of a planar sketch that is a circle or an arc (its circle), or to an edge on a circle, closed or not. It gives the centre c, the radius r, the unit normal n and the x axis x: of a sketch entity the normal and the x axis of the sketch, of an edge those of the frame of its circle. The axis is a = n, or −n reversed.
- **The curve:** the frame F with the origin c, z = a and x the x axis turned about a by φ (counterclockwise seen from the tip of a). Without a taper the surface is the cylinder of F with the radius r, with a taper the cone through the circle with the half angle |α| (`Cone` widens towards its z, so an inward taper takes the cone of F turned over, z = −a). The PCurve is the line from (0, 0) to (±2π · revolutions, ±h / cos α): u turns counterclockwise about a for a right-handed helix (it rises while it turns as a right-handed screw) and clockwise for a left-handed one, and v, the arc length along the generator, reaches the height h along a. The parameter runs over [0, 1]. The curve is `Curve::Surface`, exact.
- **Errors:** a pitch, height or number of revolutions that is not finite or not positive, or a pitch or a height within the linear resolution (or made infinite by the product or quotient of the two given): `ParameterError::HelixSize`; |α| not below π/2 or not a number: `ParameterError::HelixTaper`; a radius at the end r + h · tan α within the linear resolution: `ParameterError::HelixRadius`; a reference that is no circle or arc of a planar sketch and no edge on a circle: `FeatureError::Reference` with `WrongKind`. (Deviation from the sign-off: the taper out of range has an error of its own, as it has no radius at the end to report.)
- **The construction curve:** an object of the state next to the construction planes and points (`State::curves`, `CurveEntry { name, curve, range }`, `Located::Curve`, `EntityKind::Curve`), named by its feature, without topology and not consumed, hidden and shown as a plane or a point (`FeatureEdit::Hide`). The model view carries the curves as `CurveDisplay { name, polylines, middle }`, always complete as the planes and points; the file has `FeatureFile::Helix` and `KindFile::Curve`.
- **Who takes it:** a sweep takes it as a segment of its path, as it takes an edge, the exact curve with its axis as the direction of principle 5 (row 2); Convert takes it into a 3D sketch as a fixed curve fitted to it and into a planar sketch as the fitted fixed curve of its projection, as every curve on a surface (principle 7); the pierce point takes it as a curve. A construction point on it, a mirror and a pattern of it come when a case needs them.
- **Derivatives:** the sweep differentiates the frame along its spine and needs the spine up to the fifth derivative and bounds of them over ranges. A curve on a surface along a straight PCurve (u, v) = (u₀ + Δu · t, v₀ + Δv · t) has them as the derivatives of the surface along the line, C⁽ᵏ⁾ = Σⱼ C(k, j) · Δuʲ · Δvᵏ⁻ʲ · ∂ᵏS / ∂uʲ ∂vᵏ⁻ʲ, which the cylinder and the cone have in closed form to every order. Today `Curve::fourth_derivative` and the fifth give none for a curve on a surface; this rule adds them for a straight PCurve on a surface whose partial derivatives of that order are known, and none otherwise, as now.
- **UI:** the command Helix with the construction plane and point; its page: the circle (a circle or an arc of a sketch, a circular edge), "Defined by" with the three ways and their two values, the hand, the start angle, Reverse, and Taper with its angle and Outward. The viewer draws construction curves as it draws the curves of sketches in the model and picks them as curves, where a curve is picked.
- **Cost:** a feature with its protocol, file and page; a kind of object in the state with its reference kind and its view, as the construction point; the derivatives of a curve on a surface along a straight PCurve. About the construction point and a feature page more.

### 4. The bridge is a spline by control points with continuity at its ends

The bridge is no feature and no curve of its own: it is a spline by control points with, at each end, a contact (the end on the partner, at an end of it or at a fraction of its range), a continuity G0 to G3, a tension, and the constraints that hold them (G1 by the leg, G2 and G3 by their constraints, the tension as the length of the first leg relative to the chord). An end of continuity Gk sets k + 1 control points (its point and k more along its derivatives), so the bridge has (k₀ + 1) + (k₁ + 1) control points and the degree k₀ + k₁ + 1, and the control points that the two ends set do not overlap: G0/G0 a line, G1/G1 a cubic, G2/G2 a quintic, G3/G3 degree 7. (The previous application raised G0 to G1 in this count, so that G0/G1 was a cubic instead of a quadratic.) The start values of the control points come from the formulas of the previous application (P1 = Q + a·T, P2 = Q + 2a·T + n·a²/(n − 1)·K, …); then the solver holds them. As constraints of the sketch, the bridge follows its partners on every regeneration, in the planar and in the spatial sketch, and partners from outside the sketch enter as derivations.

### 5. The frame of the sweep is the tangent and a reference direction

Today a piece of the path carries the profile with the frame (N = B × T, B, T), B the normal of the plane of the piece. The general rule: **B is a reference direction d made perpendicular to the tangent**, B = (d − (d · T) T) / |…|. Where the path has a direction of its own, d is it; otherwise the user chooses one or the frame is the rotation-minimizing one:

| Path | d | Frame |
|---|---|---|
| a piece in a plane | the normal of the plane | as now (d ⊥ T, so B = d) |
| a helix | its axis | the screw motion: the profile keeps its position relative to the axis, as a thread needs; the side surfaces are the exact screw surfaces |
| a curve in space with a direction chosen | the direction | B as above; fails where T is parallel to d (error with the place) |
| a curve in space without a direction | none | rotation-minimizing (does not turn about the tangent, the definition the planar case already fulfils) |

The rotation-minimizing frame of a curve that is not a helix has no closed form; it is integrated along the curve (double reflection), and the sweep surface takes it as its law.

**Rows 1 to 3 by one closed form** (signed off 2026-11-30). The frame B = (d − (d · T) T) / |d × T|, N = B × T is a function of P′ and the fixed direction d alone, as today's is of P′ and the normal of the plane. The sweep surface differentiates and bounds it by its angular velocity, which has a closed form as well:

ω = T × T′ + ((d · T) (T′ · N) / |d × T|) · T + rate · |P′| · T, with T × T′ = (P′ × P″) / |P′|² and T′ · N = (P″ · N) / |P′|.

On a piece in a plane d ⊥ T, the middle term vanishes and ω is today's, (P′ × P″) · B / |P′|² · B + rate · P′. On a helix about d it is the turn about the axis (checked by hand: P = (r cos t, r sin t, c t), d = z give ω = z). So `SweepMotion` and `SweepSurface` keep a direction d instead of the normal of a plane, with the invariant that no tangent of the spine is parallel to it (|d × T| > 0 over the domain) instead of the spine lying in a plane across it; `SweepPath::normals` becomes `directions`. The direction of a segment is the one its curve has of its own: the normal of its plane (`Curve::plane`), else the axis of the cylinder or cone on which it runs as a straight PCurve (a helix). The two do not compete: a curve on a cylinder that lies in a plane is a circle across the axis or a line along it, and the normal of that plane is the axis or any normal of the line. The exact special cases of today (a line, a circle in its plane) stay those of a piece in a plane, tested against the general case. Row 4 (rotation-minimizing, integrated) stays the rebuild of the open point; rows 1 to 3 do not need it.

### 6. The sketch fillet rounds a corner where two lines end

The same edit in the planar and in the spatial sketch (the planar sketch has no sketch fillet yet either). **A fillet of radius r at a corner point C where exactly two lines end puts an arc of radius r tangent to both, on the inner side of their angle, and the lines end where the arc touches them.** Everything else follows from existing constraints: the arc's ends are new points T₁ and T₂, which become the ends of the lines in place of C; the arc gets `Tangent` with each line and a `Radius` of r. The corner point C always stays, as the virtual sharp: a point held on both straight lines by two `PointOnCurve`, so that what held the corner still holds it and a dimension can be added to it later. Constraints on the lines themselves stay on them (horizontal, parallel, equal length, which then measures the shortened line). The arc is construction geometry if both lines are, otherwise not.

| Corner | Result |
|---|---|
| two lines end at C, at an angle | arc tangent to both, the lines shortened to T₁ and T₂, C on both straight lines |
| more or fewer than two entities end at C, or one is no line | `WrongEntityKind` with the name of the entity, or of C if fewer than two |
| the lines are parallel at C (angle times the length of the shorter line within the linear resolution) | `Degenerate` with the name of C: no arc touches both |
| a tangent point lies at or beyond the far end of its line (r · cot(θ/2) ≥ the length of the line, θ the angle between the lines) | `Degenerate` with the name of the line: the radius is too large |
| a radius within the linear resolution | `Degenerate` with the name of C |
| a line belongs to a derivation (a corner of a derivation stays where it puts it, the lines pass through it) | `Derived` |
| a radius not positive, or not finite | `OutOfRange(Positive)` |

**Degrees of freedom:** the fillet with its radius removes none (two lines from a corner: 6 in the plane, 9 in space, before and after). In space one of its rows is redundant: the line through C and T₂ lies in the plane of the arc already when C and T₂ do, so "the second line in the plane of the arc" adds no condition. The analysis counts the rank, so the degrees of freedom are right, and a redundant row whose residual vanishes is no contradiction.

**Not included:** a fillet between a line and an arc or between two arcs, a fillet of two entities picked instead of their corner, and the sketch chamfer. They come with the same rule of "tangent to both, the entities end where it touches them" once a case needs them.

### 7. A spatial sketch takes the model as it is

The planar sketch takes objects of the model by derivations: Convert projects them along its normal into its plane, Offset moves the projection sideways, Intersection takes the points where curves pierce the plane, Silhouette the outline of curved faces. **In a spatial sketch Convert is the identity: the sources stay where they are, in the frame of the sketch, and become the entity of their curve where the spatial sketch has its kind.** Everything else of Convert stays: the keys, the shared points of edges that meet at a vertex, a face standing for its edges, the sync at every regeneration. Offset, Intersection and Silhouette are projections onto the plane; a spatial sketch has none and refuses them with `PlanarOnly`.

| Source | In the spatial sketch |
|---|---|
| a vertex, a point of an earlier sketch | a point at its place |
| a straight edge, a line of a sketch | a line on the points of its ends |
| an edge on a circle that is not closed, an arc of a sketch | an arc on its centre, its ends and its middle |
| a face, a region of a sketch | its edges, as each of them |
| a closed circle, an ellipse, a spline, a B-spline or intersection edge | open, see below |

**Open:** the spatial sketch has no entity for a closed circle (a circle needs a plane, which the planar circle entity takes from its sketch) or for a curve that its points do not define (an ellipse in space, a B-spline edge, an intersection curve). The planar sketch has the same gap for B-spline edges (Convert of a B-spline edge is an open point of [sketch-spline.md](sketch-spline.md)). Two ways:

1. **For now only what the table names**; the others are refused, as Convert refuses a B-spline edge today. The gap stays until a case needs it.
2. **A fixed curve as an entity of its own:** a derived entity that carries the curve of its source instead of building it from points, with its ends as derived points. It takes `PointOnCurve` (the distance from its nearest point, by projection), tangency at its ends (its tangent there is given), serves as a piece of a path and as the partner of a bridge. It closes the gap in both kinds of sketch, but needs a residual by projection in the solver, which the solver has not yet.

Chosen: 2 (2026-11-29). The fixed curve in detail:

- **Data:** `FixedCurveEntity { curve, t0, t1, ends }`: the curve of the source in the coordinates of the sketch over its range, the derived points at its ends (none for a closed curve). It exists only as what Convert yields, in both kinds of sketch: in the planar sketch for a curve whose projection is no line, circle or ellipse (a B-spline edge, an intersection curve: its projection along the normal), in the spatial sketch for a closed circle and every curve that is no line or arc. Its curve is a line, a circle, an ellipse or a NURBS curve: a curve on a surface (an intersection curve, a helix) is fitted by Convert, within the accuracy of the fits of the kernel (a tenth of the linear resolution), by a NURBS curve of the same parameter. Every sync replaces its curve with that of the source. No edit adds one (`WrongEntityKind`), and a file refuses one that belongs to no derivation.
- **Solver:** no unknowns and no implicit rows; its ends are held as every derived point is.
- **A point on it** (`PointOnCurve`): on a periodic curve all around (as a point on an arc lies on its circle), on another over the range of the entity and beyond its ends on the tangent there (as a point on a line lies on its extension; the continuation of the last polynomial piece of a NURBS curve is no carrier a point could be meant to lie on). The rows: the components of p − q(p) across the tangent at q, q(p) its nearest point. In the plane one row, the signed distance along the normal; in space two, across in the basis taken when the system is built from the tangent at the foot of the stored point. q is found by Newton from the parameter of the stored foot, without allocation; the derivative is exact: dq/dp = t tᵀ / (1 − κ (p − q) · n), with t, κ and n of the curve at q.
- **Tangency** at an end it shares with a line or an arc: the tangent of the other at the common point parallel to the given tangent of the fixed curve there (a line: the components of its direction across it; an arc: its radius perpendicular to it and, in space, the tangent in the plane of the arc). Tangency elsewhere and G2, G3 with a fixed curve are refused (`WrongEntityKind`).
- **Regions, paths, snapping:** it is a curve like any other (its ends and its points are snap points).
- **Edits:** as every derived entity, not deleted, split, trimmed or moved on its own (`Derived`).
- **File:** the curve is kept with the entity exactly as the sketch holds it: a line, a circle or an ellipse by its frame and sizes, a NURBS curve by its knots, control points, weights and winding. The file needs it to solve the sketch when it is read; the next regeneration brings it up to date with its source.
- **Deviation from the sign-off:** the sign-off had the file fit a curve on a surface when it is written. The fit moved to Convert instead: a fit when the file is written would make a reopened sketch differ from the saved one by up to the accuracy of the fit (above the target of the solver, so a point on the curve would move), and a fit can fail, which writing a file cannot. Fitted at Convert, the sketch holds the same curve before and after the file, and a failed fit is a failed derivation (`ProjectionUnsupported`).
- **Protocol:** the view of the entity has its ends and its polylines; the UI never adds one.

Signed off (2026-11-29): the file as above, tangency with a fixed curve only at a shared end.

### 8. A plane enters a spatial sketch as a fixed plane

**Signed off (2026-11-30).** The table of principle 1 has the relation "on a plane": a point or a line of a spatial sketch on a plane of the model or on x = 0, y = 0, z = 0 of the frame. The frame of a spatial sketch is that of the world, so its planes x = 0, y = 0 and z = 0 are the base planes Right, Front and Top: one source of planes, not two.

**A plane enters a spatial sketch as a curve does, by a derivation: the derivation `Plane` of a plane choice (`PlaneChoice`, the same choice a planar sketch is placed by) yields a fixed plane, a derived entity that carries the plane (its origin and unit normal in the frame of the sketch) and is replaced by the plane of its source at every sync.** The relation `OnPlane` takes an object of the sketch and a fixed plane; its rows are the components of its points across the plane.

| Source of the plane | The fixed plane |
|---|---|
| a base plane (Top, Front, Right) | z = 0, y = 0, x = 0 of the frame |
| a construction plane | its plane, synced |
| a planar face | the plane of its surface, synced; a piece of a split face as the face |
| a face whose surface is no plane, an edge, a vertex, a sketch entity | refused, as a plane choice refuses it |
| any source, in a planar sketch | refused (`SpatialOnly`): its plane is the sketch's |

| Object on the plane | Rows |
|---|---|
| a point | 1: n · (p − o) = 0 |
| a line | 2: both of its ends |
| an arc, a spline, a fixed curve | refused (`WrongEntityKind`) until a case needs them; an arc would take three rows (start, middle, end), a spline one per fit point and per given derivative |

- **Data:** `FixedPlaneEntity { origin, normal }`, an entity without a curve and without points (no snap points, no regions, no path); the derivation keeps its sources. `GeometricConstraint::PointOnPlane { point, plane }` and `LineOnPlane { line, plane }` (`ConstraintSpec` likewise).
- **The planes of the frame:** a spatial sketch has the fixed planes z = 0, x = 0 and y = 0 of its frame with itself, as it has its origin: made with the sketch, named 3D Sketch n / Plane 1, 2 and 3, never removed or changed (`SketchError::Origin`), left out of the file and made again when it is read. The view of a sketch names the base plane each of them is (`EntitySpec::FixedPlane { base }`), so that a pick of Top, Front or Right in a 3D sketch is the plane of its frame. The derivation `Plane` takes construction planes and planar faces.
- **Deviation from the sign-off:** the sign-off had the base planes enter by the derivation, as one plane choice among the others. A derivation takes references, and a base plane is none: it is no object of the state, only a value of the plane choice. The frame of a spatial sketch is that of the world, so the base planes are the planes of its frame, which the sketch has with itself as it has its origin; still one source of each plane. They need no derivation and no sync, as they never move.
- **Solver:** no unknowns; one row per point as above, linear in the point.
- **UI:** the relation is offered for points or lines together with a plane in a 3D sketch: a base plane (the plane of the frame it is), a construction plane or a planar face of the model (the implicit derivation is made as for a dimension to geometry of the model). The fixed plane is not drawn in the sketch; in a 3D sketch the model shows its base planes and construction planes, which a planar sketch hides because they would lie over its plane.
- **Cost:** an entity kind, a derivation kind, a constraint with its rows, the protocol (version), the file, the UI relation. About the size of the fixed curve without its projection.

## Order of the work

Each step is usable on its own and leaves main green.

1. **Spatial sketch** (principle 1), in increments:
   1. The quantities of the system in three components and the system in d dimensions; the planar sketch spatial-ready and unchanged (bit-identical results, all tests).
   2. The spatial sketch in `pm-sketch`: points, lines and splines through fit points, with the constraints of the table that need no arc (along x and y, parallel, perpendicular, collinear, equal length, midpoint, symmetric, point on a line, fix, the distances, the angle). What works in the plane is refused with `PlanarOnly`.
   3. Arcs in space with their implicit equations, tangent, G2, concentric, point on an arc, radius, opening angle (done, `083063c73`); the sketch fillet as an edit of both kinds of sketch (principle 6), with its operation in the protocol and a tool in the planar sketcher.
   4. The spatial sketch feature, in two parts:
      1. The feature, the protocol, the file and the API: a sketch feature lies in a plane or in the space of the part (`SketchPlacement::Space`, the frame of the world, `FeatureSpec::SpatialSketch`, the token `SpatialSketch`), the file keeps the space of a sketch and the z of its points, and the constraints along z and the distance in z (`DepthLine`, `DepthPoints`, `DepthDistance`, refused with `SpatialOnly` in a planar sketch). Done.
      2. Derivations of the model taken as they are in space (principle 7): the fixed curve with a point on it, Convert in space, the file. Done. Open:
         1. Convert of a curve whose projection is no line or conic (a B-spline edge, an intersection curve) into a planar sketch as a fixed curve of its projection: a NURBS curve projected exactly (an affine map of its parameter), a curve on a surface fitted in the plane. Done.
         2. Tangency of a line or an arc with a fixed curve at a shared end: the fixed curve takes part as the line along its unit tangent at that end (the equations of tangency take a straight direction, of a line or given). Done.
         3. On a plane of the model (a constraint of a point of a spatial sketch), principle 8. Done.
   5. The UI, in two parts:
      1. The command that creates a 3D sketch; a free position on the work plane through the last point (the anchor of the tool, else what it holds while dragging, else the origin), XY, YZ or ZX, the one facing the view most where the chosen one is seen edge-on, Tab for the next, marked at the pointer with its name; the axes of the frame through the last point, which the pointer follows and which make their relation (along x, y, z); a point, the middle of a line, a point of the model and a curve where they lie in space; the tools and relations a 3D sketch has (`SPATIAL_TOOLS`, along z only in space, the pierce point, the grid, the angle raster and the derivations that project only in a plane). The kernel offers no snap points of a plane in space. Done.
      2. The geometry of a dimension in space: the kernel measures it where it lies (the points of a distance and its axis x, y or z; the centre and the normal of a radius; the vertex, the start, the sweep and the normal of an angle, unsigned in space, its vertex between skew lines the middle of their nearest points), the label is an offset in space (z = 0 in a planar sketch), the distances a pair offers include the one in z. The UI draws a dimension in its plane: a radius and an angle across their normal; a distance with its dimension line through the label along its direction, the label without a place off its middle in the plane through it that faces the viewer; a free position of a 3D sketch goes on that plane while a label is placed or moved, and the distance along the one axis the pointer lies between the points in is chosen, as in the plane. A planar sketch is the case in which every normal is +z. Done.
   6. Sweep and loft along it, in two parts:
      1. Row 1 of principle 5 for the pieces of a spatial sketch: each piece of a path carries the normal of the plane its curve lies in (`Curve::plane`: a circle or an ellipse that of its frame, a NURBS curve that of its control points, laid through them with `Plane::through_points`, the rule the planar faces of the operations take as well), any one along a straight piece; none for a spline that leaves every plane, which the sweep refuses with `UnsupportedPath` naming the spline. Lines and arcs in different planes and splines in a plane sweep; a loft takes the curves of a 3D sketch as guides as it takes those of a planar one. Done.
      2. Row 4 done: a segment without a direction of its own takes the frame that does not turn about the tangent (`SweepMotion::minimizing`), the frame by a reference across the tangent cone of the segment turned about T by ψ = −∫ (d · T)(T′ · N) / |d × T| ds, kept per span of the spine as its arc length is; its angular velocity is T × T′ + rate · P′, and the bounds of the surface take ψ as a turn of the profile against the frame by the reference, like the twist. In a plane it is made as the frame of the plane, tested against the integrated one. A closed path closes where the twist and the turn its frames gather around it make whole turns (see the open points). Row 3 done: the sweep takes a direction, chosen as the extrusion's (a base axis, an edge, a line or circle of a sketch, a face, a plane), for the segments of its path without a direction of their own; with a direction, a segment is carried by the frame of that direction wherever its tangent does not run along it (`CurveEval::tangent_along`, the tangent cone halved to the parameter resolution), the one closed form of rows 1 to 3, and otherwise fails with `TangentAlongDirection` naming its entity; a helix only about its axis, whose turns the motion proves apart. Done.
2. **Helix** (principle 3) with the **sweep along it** (principle 5, rows 1 and 2), in increments:
   1. The derivatives of a curve on a surface along a straight PCurve to the fifth, with their bounds; the helix as a curve of the geometry. Done (`babf8dd22`).
   2. The frame of the sweep by a direction (rows 1 to 3 by one closed form) in `SweepMotion`, `SweepSurface` and `SweepPath`, the plane pieces unchanged. Done: the plane pieces are decided once when the motion is made (`SweepMotion::lies_across`) and keep the formulas of a plane spine, tested against the general ones; a segment out of the plane across its direction was refused until row 3 (1.6.2) carried it by any direction its tangent never runs along.
   3. The construction curve in the state and the helix feature: protocol, file, API. Done.
   4. The sweep along a construction curve; Convert and the pierce point of it. Done: the sweep surface takes a helix as its spine (any spine with its higher derivatives in closed form, the arc length in closed form on a cylinder and a cone), Convert and the intersection take a construction curve as an edge, the sketcher offers both; the sweep feature takes a helix into its path, the operation sweeps along a helix, tapered or not, as one segment and refuses overlapping turns by what the motion keeps (see the open points).
   5. The UI: the helix page, construction curves drawn and picked. Done: the revolutions are a count of their own unit (rev), stepped by a quarter turn; switching "Defined by" keeps the curve (the values converted); the taper starts at 5° outward when switched on.
3. **Spline handles** (principle 2), in the planar and the spatial sketch: handle points, legs, the edit "show handle" at an end, dragging, G1 by `Parallel` on the leg, the change of the translator. UI: handles and legs drawn and draggable, the comb of the open sketch. In increments:
   1. The kernel: the spline refers to its handle points (`CubicEnds<P>`, none for a natural end), its derivative at an end D₀ = 3·(H₀ − P₀), D₁ = 3·(Pₙ − H₁) by its parameter; the handles are points of the spline, not on its curve. A handle always comes with its leg, a construction line from the end to it, so that ordinary relations hold it: the edit "show handle" at an end puts both where the derivative there is now (natural or not), so that the spline keeps its shape; a cut gives each new end of a piece a handle and a leg at its derivative there; a file with stored derivatives, and the translators, put them at H = P ± D / 3 under new names. Deleting a handle point takes its leg and leaves the end natural (the spline goes on without it, as without a fit point); deleting the end point of an open spline takes the handle of that end; deleting the spline takes its handles, which shape nothing else. Protocol, file and API carry the handles by name. Done: at a cut the legs of the two pieces get `Collinear` where they meet at one place of the original (not where the curve crosses itself), the G1 part of the G2 the principle asks for there, which step 5 adds; a handle at an original end moves towards its end by the share of the parameter the piece takes, so that the piece keeps its shape.
   2. The UI: the command "show handle" at an end of a spline; handles and legs are drawn and dragged as the points and construction lines they are; the curvature comb of the splines of the open sketch, from samples the kernel gives. Done: "Show handles" on the Sketch tab gives every end without a handle of the selected open splines one, in one step of the history; "Curvature comb" switches the comb of the splines of the open sketch on and off, asked with the comb of the Evaluate tab (which takes entities of the open sketch as they are now) after every change and drawn as it draws it, and gives way while a panel of the Evaluate tab is shown. A leg goes with either of its points in the deletion of the UI as in the kernel, so that a handle and the end it is on are deleted on their own.
4. **Splines by control points**: entity, tool, insert and delete a control point, raise the degree, convert between both kinds of spline. Insert and delete a fit point. In increments:
   1. The kernel: the entity `ControlPointSplineEntity { points, degree, closed, knots }`, the B-spline of degree p over its n control points, clamped from the first point to the last (open) or periodic (closed), its parameter over [0, 1]. Its knots are uniform (`None`: of an open spline p + 1 at 0 and at 1 and n − p − 1 evenly between, of a closed one the n + 1 of one period evenly from 0 to 1) or its own, the knot vector as the curve takes it, which only the edits that keep the shape give it (insert, raise, a cut). Every inner knot has a multiplicity of at most p − 2, the rule of every NURBS of the kernel (C2 everywhere): a spline of degree 1 or 2 is one Bézier span (n = p + 1), a closed one has the degree 3 or more and at least four points; the degree is at most `MAX_NURBS_DEGREE`. The spline adds no equation; its curve follows its points; where its polygon gives no regular curve it is degenerate there, as a spline through coinciding points. It is a curve like the spline through points for regions, snapping, dimensions, the solver and the offset (which refuses both).
      - **Legs, for both kinds of spline:** the legs of a spline are the construction lines that join the pairs of points it is shaped by: through points an end and its handle, by control points two neighbours (and the last and the first of a closed one), its control polygon. Every edit that gives a spline points adds the legs it lacks (adding the spline, showing a handle, a cut, the edits of 4.2); deleting the spline deletes its legs, then its points that nothing else uses (as the ends of a deleted line). A user's construction line on such a pair is a leg. (Change for handles: deleting a spline deleted its handles even where a constraint held them; by the one rule such a handle stays, as a fit point does.)
      - **Deleting a control point:** the spline goes on without it, as a spline through points without a fit point: the same degree and one knot less, of its own knots the one nearest to where the point acts most (its Greville abscissa, the mean of the p knots after its first), of two equally near the earlier; uniform knots stay uniform. Where the points left are too few for the degree, it drops to their number less one, over uniform knots (one Bézier span; a closed spline over one knot interval per point); an open spline of fewer than two and a closed one of fewer than four points goes. A closed spline whose knot at 0 goes starts at the next knot: its knots move to start at 0 again and its points to start with the one of that knot. The legs on the point go with it; the leg between its neighbours is added.
      - **Cut** (split and trim): a piece is the same curve over its part ([`Nurbs::piece`]), its knots its own (scaled to [0, 1]), its control points the points of the cut at its ends and, between them, points of the spline where one lies and new points elsewhere (the rule of 4.2); the legs of the two pieces at a cut get `Collinear` as those of the pieces of a spline through points (G2 in step 5).
      - Protocol (`EntitySpec::ControlPointSpline`), file, API.
      - Done: the entity, its curve, the legs of both kinds of spline (`EntityGeometry::leg_pairs`, added by adding a spline, by a cut and where a point goes), deleting a control point, the cut, protocol 50, file and API; the sketcher knows the kind (its points, its legs, what it lets go of, the comb), without a tool yet. In the geometry the same curve in a larger space, `Nurbs::refined` (blossoms, `Segment::blossom` and `Segment::elevated`, which the interpolation takes as well), with the knots of insertion and elevation (`KnotVector::with_knot`, `KnotVector::elevated`); Boehm's insertion stays for the rows of the import (`insert_knot`), tested against it.
   2. The edits, each exact or refused:
      - **Insert a point** at the point of the curve nearest to a given position (`InsertSplinePoint`): a spline through points gets a fit point there and its nodes as its own with the new node (the shape stays, as the cubic through one more point of itself is itself; centripetal nodes taken anew would move the curve, by 0.25 mm on a spline of 12 mm in the test); a spline by control points gets a knot there and with it one control point more (the shape stays), refused where the knot would have the multiplicity p − 1 (`KnotMultiplicity`: a spline of degree 1 or 2 is raised first). A spline whose parameters followed its points (centripetal nodes, uniform knots) takes them as its own, as the pieces of a cut do.
      - **Raise the degree** by one (`RaiseSplineDegree`), of a spline by control points: every knot once more, the shape stays; refused at `MAX_NURBS_DEGREE`.
      - **Convert** (`ConvertSpline`): through points → by control points, the cubic B-spline it is, its knots the nodes; by control points → through points where it is a cubic (whose inner knots are simple, as every cubic of the kernel is C2): its points at the knots as fit points, its knots as nodes, the derivatives at the ends of an open one as handles; otherwise refused (`NotCubic`), as an approximation would be another curve. A closed spline through points takes nodes of its own for that, the parameters of its points and 1 for the return to the first.
      - Done: the three edits (`spline_edit.rs`), their operations (protocol 50 still, as it was not released between), the errors `KnotMultiplicity`, `DegreeLimit` and `NotCubic`, and closed splines through points with nodes of their own. The cut retires the original by the same rule (`Sketch::retire`).
      - **The points of these edits:** the spline takes the points of its new form; one where a point of the old one lies (within the linear resolution) is that point with its constraints, the others are new points; the old points it no longer uses go where nothing else uses them (no entity, no constraint), as the ends of a deleted line; its legs follow its new pairs: those of old pairs it no longer has go, those of new pairs are added. Insertion and degree elevation are one operation of the geometry, the same curve in a larger space ([`Nurbs::refined`]: each control point the blossom of the polynomial piece of a span around it at the knots after it).
   3. The UI: the tool (a degree, at most the number of points less one while it draws), the commands insert point, raise degree and convert; the control polygon drawn as the construction lines it is.
5. **G2 and G3** as constraints; the **bridge** as a tool of the planar and the spatial sketch.

## Open points


  |---|---|---|---|---|---|


  |---|---|---|---|---|

- Building row 4 means rebuilding the sweep surface and the motion of the sweep: both carry a constant binormal of a plane spine (`SweepMotion`, the angular velocity of `SweepSurface`, its exact special cases, its interval bounds, the mitres and pieces of the operation). With a frame that is integrated along the spine (its angular velocity κ B in closed form from P′ and P″, the frame itself kept at the boundaries of the spans in a deterministic cache, as the arc length of a spine already is), the plane spine is the case of a constant B. Cost: a rework of about 1700 lines of `sweep_surface.rs` and the motion of the operation, and the tests of both. Row 3 (a chosen direction) has a closed form and comes with it.
- **A closed path in space.** Built with row 4 (2026-11-30). A closed path brings the profile back turned about the tangent at its start by the twist over its length and by the angle its frames gather around it (the holonomy; the motions of the segments and the turns at the corners composed, `SweepPath::holonomy`): none for a path in a plane, in general not none for one in space, also of lines and arcs each in its plane. The closure tested the twist alone, which a path in a plane fulfils; a closed path in space was taken as closed where it was not. The rule now takes both: the path closes where they make whole turns, and otherwise fails as a twist that does not close, for which the feature unites the halves of the path cut open (step 8 of the feature). Decided (signed off 2026-12-01): a closed path in space closes by default with the least twist that makes up for its holonomy, the angle in (−π, π] taken away evenly over its length (the frame of least turn about the tangent that closes, the closed form of row 4 on a closed curve), so that a user who gives no twist gets a closed body without a step; the twist the user gives counts on top of it (`SweepPath::frames_closed`, applied by the feature). A path with a corner takes no twist at all (its mitres join straight pieces without twist only), so its frames stay as they come back and it keeps the halves with a step.
- **A sweep along a segment that runs the tool through itself.** Decided (2026-11-30). The sweep assumes that one segment does not run its tool through itself: it refuses a NURBS segment whose tangent may turn by more than half a turn (`UnsupportedPath`), and the feature looks for a tool that crosses itself only across several segments (its step 7, which then unites the pieces of the path, and fails for a sheet). The check of a body for crossing itself (`crosses_itself`) looks at pairs of faces without a common edge or vertex. A helix turns its frame by a full turn per revolution, and where the profile reaches further along the axis than the pitch its turns overlap; along one segment each edge of the profile would sweep one face over all the turns (the tube of a round profile a single face), which cuts itself unseen. The first choice, one segment per curve with the overlap refused, has no check that sees it.

  The cut into half turns was tried and does not help: the pieces of one helix lie on one surface (a sweep along one spine is one surface, wherever a piece places its profile), and the intersection of two surfaces takes a surface that meets itself as coincident, not as crossing (measured: the tube of the third half turn against that of the first, the same surface, gives no curve; the same tube moved by the pitch as a surface of its own gives the two curves).

  **Rule: one segment per helix, and the turns are proven apart by what the motion keeps.** Seen from axes that turn with the helix about its axis (radial, tangential, along the axis), the frame moves along the generator of the cone the helix runs on, by c · (tan α, 1) per radian in (r, h), r the distance from the axis, h the height along it, c the rise per radian, α the half angle (0 on a cylinder, where the motion is a screw). So every point keeps g = h · cos α + r · sin α − c / cos α · φ, φ its angle about the axis (continuous over the profile), and two points of the profile meet along the sweep only where their g differ by whole turns, 2π · |c| / cos α apart (the pitch on a cylinder). On a cone the frame also tilts against the turning axes as the radius grows, monotonically along the helix: a point leaves its place by at most the reach of the profile from the spine times the angle the frame turns between the ends of the segment, which changes its g by at most that times 1 + |c| / (cos α · r_min); 0 on a cylinder. The sweep refuses a profile whose span in g and twice that drift are not below the distance of the turns, within the linear resolution, as a profile whose turns overlap or touch (`SweepError::TurnsOverlap`), unless the helix with the angle the profile spans makes less than a turn. The span is bounded from the boxes of the edges of the profile, each cut into 64 pieces: conservative, it refuses a profile whose parts lie at different distances from the axis and would pass each other. A profile that reaches the axis has no continuous angle and is refused. The arc length of the helix is in closed form (`SurfaceCurve::closed_length`): on a cylinder its speed is constant, on a cone it is √((Δu·ρ(v))² + Δv²) with the radius ρ linear along the line, integrated in closed form without cancellation (`pm_numerics::hypotenuse_integral`, with the inverse hyperbolic sine `pm_numerics::asinh`). Measured (2026-12-01): the test of the tapered springs from 8.0 s to 1.2 s, as fast as the cylindrical ones (1.3 s); before, the sweep took the length on a cone from the arc length kept per span.
- Not in this plan: circles and ellipses in the spatial sketch, a spiral in a plane, variable pitch, projected curves and curves from intersections (Project Curve, Edit Curve of the previous application), which come later as curve features of their own.
