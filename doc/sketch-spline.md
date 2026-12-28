# Splines in the sketch

## Goal

The sketch has splines through fit points (`InterpolatingSpline`) as an entity like any other: in the solver, in regions and loops, in every feature that takes regions or curves (Extrude, Revolve, Loft, Sweep, Planar Surface), in the protocol, in the file, in the UI and in the translator of the library (`skFitSpline`, 542 parts of the library fail on it first, see [library-goal.md](library-goal.md)). The curve is the same one CADFS builds, so that volume, area and position of a part agree within the tolerances of the library.

A curve shaped by its control points outside a sketch, rebuilt from Edges, sketch curves or construction curves, is the Edit Curve ([edit-curve.md](edit-curve.md)).

## Principle

**A spline is the curve of its fit points at their parameters.** The parameters follow from the points: centripetal ones are taken anew wherever the points lie, and those a spline has of its own, as a piece of another one, go with its points (see Pieces). The fit points are points of the sketch like all others: other entities share them, constraints hold them, the solver moves them. The spline itself brings no equation into the solver; its curve follows from the position of its points, just as the curve of an arc follows from center, start, middle and end. The derivatives at the ends are given vectors of the plane (as the radius of a circle is stored, but is not an unknown); they stay as they are when the points move.

**The curve:** the cubic B-spline through the fit points, C2 everywhere, with simple knots at the parameters of the points. The parameters are centripetal: 0 at the first point, then the square roots of the distances of consecutive points summed up and divided by their sum, so that the last point lies at 1. At an open end the given first derivative with respect to this parameter applies; without it the end is natural (second derivative zero). A closed spline is periodic, C2 at the start too. The interpolation is a method of the geometry (`NurbsCurve::interpolating`, `centripetal_nodes`), the choice of parameters belongs to the definition of the entity (table of the curves in `pm-sketch`).

**The surfaces of the features:** Extrude and Sweep take the curve as it is (`Surface::Extrusion`, `SweepSurface`). For Revolve the geometry has no surface of revolution of its own; the revolution of a B-spline is a NURBS surface (`NurbsSurface::revolution`): lengthwise exactly the curve itself (its piece over the range of the edge, `NurbsCurve::piece`), with its weights the same at every angle, across the circle of the rotation as a cubic spline through its points at equal angles (periodic for a full rotation, otherwise clamped with the tangents of the circle). The spacing of the sample sites follows from the error bound of the cubic spline, √2 · 5/384 · h⁴ times the largest distance of a control point from the axis, so that the surface lies within `FIT_ACCURACY` of the exact surface of revolution; at u = 0 it is the curve itself, u is the angle of rotation. An end of the curve within its tolerance on the axis is put onto the axis: a row of control points in one point, a pole that the NURBS surface knows.

**What a curve can do, the spline can do.** The regions work on `Curve` (intersections, nodes, order at the nodes, cycles, area); the area of a curve without weights is exact in closed form (Kronrod rule per span, exact for the degree 2p − 1 of the integrand).

**The intersections in the sketch are intersections in its plane.** All curves of a sketch lie in z = 0; the sketch intersects them with `intersect_curve_in_plane`. Against a line or a circle the general path then takes the signed distance (m · (B − o) or |B − c| − r) instead of the unsigned distance: its roots and extrema between the start values find two intersections that lie closer together than two start values. The case in which this became visible: a spline that arrives at the common end of an arc at 0.34° against its tangent and intersects it flatly 0.8 mm before it (a family of about 40 parts of the library that so far failed at "an imprint edge that bounds no region"); without a sign the distance there shows only a minimum at the end.

**A curve that can intersect itself is intersected with itself.** Lines, circles and ellipses never intersect themselves; a spline is split at its spans and then where it turns until the tangents of each piece lie within 80° around one direction (its tangent cone): such a piece runs forward along this direction, two of its points at least a sixth as far apart as the arc between them is long, and so does not meet itself, nor lie on itself within the tolerance over more than a few times that. A piece is cut in its middle, one with a sharp turn in the turn itself. Any two pieces whose boxes meet are intersected; the joint of two neighbors is not an intersection. At a turn sharper than the linear resolution the two sides lie within it of each other beside the corner. That is no intersection either where they part from there; where they stay on each other up to an end of the curve, the spline runs back along itself: the regions are refused with `OverlapsItself` and its name, since an edge there would be a piece of the same curve twice. A curve that leaves a node and returns to it passes it twice, with the loop in between as an edge; two passes between which it stays at the node (its middle within the linear resolution) are one, as before. What an entity treats specially (offset, constraints on the curve, dimension), the spline does not take; that is absent, not half present. Split and trim take it like any curve (see Pieces).

## Cases

| Case | Curve | Error |
|---|---|---|
| open, both derivatives given | cubic, clamped at both ends | – |
| open, one derivative given | clamped at this end, natural at the other | – |
| open, no derivative | natural at both ends; two points: the segment | – |
| closed | periodic C2; below four intervals each is halved (same curve, the periodic knot vector needs four control points) | – |
| two consecutive fit points within the linear resolution | – | `Degenerate` (no parameter interval) |
| a point twice, open below two, closed below three points | – | `Degenerate` on insertion |
| curve not regular (cusp) | – | `Degenerate` |
| curve that all but turns back on itself: it would stand still if its points moved by no more than the resolution at which a sketch counts as solved (`CONSTRAINT_RESOLUTION`), e.g. one that a relation folds onto a line | – | `Degenerate`: its two sides lie a rounding apart, another one after each solve, and it would be a curve at one place and none at the next |
| spline intersects itself | node at the intersection, the loop an edge from the node back to it | – |
| spline runs back along itself within the linear resolution, up to one of its ends | – | `OverlapsItself` (in the regions) |
| `Tangent`, `Perpendicular` with an open spline | by the leg of its end that lies on the other curve ([space-curves.md](space-curves.md), principle 11) | `NotOnEntity` if no end lies on it |
| `PointOnCurve` with the spline, open or closed, through points or by control points | the point lies on it wherever its points go, beyond an end on the tangent there (see A point on the spline) | – |
| every other constraint with a spline through points, G2 and G3 among them | – | `WrongEntityKind` |
| split, trim | pieces with the parameters of the original (see Pieces) | – |
| extend, open | the same curve and its prolongation, up to the other curve (see Extension) | `NoIntersection` if the prolongation does not meet it |
| extend, closed | – | `WrongEntityKind` |
| offset | – | `NotOffsettable` |
| own parameters that are not valid (not one per point, not ascending from 0 to 1) or on a closed spline | – | `Degenerate` on insertion |
| a fit point is deleted, enough remain (open two, closed three) | through the remaining points; a derivative at the deleted end goes with it, the new end is natural | – |
| a fit point is deleted, too few remain | none: the point is needed for the spline, it goes with it like a line with its end (the UI then does not offer deleting the point) | – |

In the translator: `points` are the fit points, the first and the last as ends (connected within `JOIN_DISTANCE` as for lines), the inner ones as points of their coordinates. If the last point is bit-identical to the first, the spline is closed (without the repeated point). `startDerivative`, `endDerivative` are rotated into the frame of the kernel like points. A closed spline with a derivative and unknown keys are `Unsupported`.

## Pieces

**Goal:** split and trim take every curve the sketch has as an entity and do not change its shape.

**Principle 1: a piece is the entity of the same curve over a part of its range.** Split and trim only determine which parts of the range remain; what a part is, is said by a single function of the entity.

**Principle 2: a spline is the curve of its fit points at their parameters** (instead of: its fit points and nothing else). Without own parameters they are centripetal, as before. A piece keeps the parameters of the original: its fit points are those of the original in the part and the intersection points as ends, at every cut the derivative of the original is given, at an end of the original its condition stays. The clamped cubic spline through given points at given parameters is unique, so the piece is the original. If its end lies on a point that lies on the curve only within the linear resolution (below), it deviates by at most that.

**Principle 3: places of a curve are distinguished by their parameter, not by their location.** A spline that intersects itself is at one location twice; it is split at both parameters, and a fit point is the place of its parameter.

**Principle 4: the parameters a spline has of its own go with its points** (`moved_nodes`, `Sketch::carry_own_nodes`). They belong to the places the points had when the parameters were taken: a short span there has a small interval. Where the points move and the intervals stay, the spline runs through a span that became long in the time of a short one, or lingers in a span that became short, and swings out in wide loops beside its points; it did so with every inserted point, piece and converted spline. So each interval grows by the factor by which the distance of its two points grew, and all are divided by their sum: over each span the spline keeps the speed it had. Three things follow. Points that stay keep the parameters to the last digit, so a split, an inserted point and a file change nothing. A rigid motion and a scaling keep the shape. And the factors of several steps multiply, so it does not matter whether a point was dragged there in small steps or in one, and dragged back it brings the old curve back. A distance counts at least as the linear resolution, so that a point that passes over its neighbor keeps an interval.

| Entity | Piece | Trim needs intersections | Split |
|---|---|---|---|
| line | line | 1 | yes |
| arc | arc with the same center | 1 | yes |
| circle | arc with the same center | 2 | no (no ends) |
| ellipse | elliptical arc with the same three points | 2 | no (no ends) |
| elliptical arc | elliptical arc with the same three points | 1 | yes |
| open spline | open spline according to principle 2 | 1 | yes |
| closed spline | open spline according to principle 2, also across the start | 2 | no (no ends) |
| point, text | – (`WrongEntityKind`) | – | – |

- **What cuts:** every other curve of the sketch, also construction geometry, but not the legs of the spline itself, its handles and its control polygon. A spline crosses its polygon wherever it turns the other way, and nobody means that place.
- **The parallel of a freeform curve** in an offset is no spline until it is edited; then it becomes one by control points and is cut as one ([sketch-outside.md](sketch-outside.md#what-the-user-takes-over-from-an-offset)).
- **Point at the cut:** if it lies within the linear resolution on a fit point, on an end of the cutting entity or on the point of the other cut of the same operation (self-crossing), that point is taken, otherwise a new one, which the cutting entity holds if it takes `PointOnCurve`. The two ends of a single loop stay two points at the same location. Two pieces of a spline share it as a common end.
- **Dragging afterwards:** where a solve moves the points, the parameters go with them, and the given derivatives stay as they are (principle 4). Two pieces stay tangent at their common point, because both have the same derivative.
- **Deleting a fit point of a piece:** its parameter goes with it; after an end the remaining ones run from 0 to 1 again, and the derivative at the other end is scaled with them.
- **Constraints:** a point held on the spline goes with the piece it lies on (see A point on the spline); those on its points stay with the points, and those on the legs of its handles with the legs (tangent and perpendicular at an end are relations of its leg: [space-curves.md](space-curves.md), principle 11).
- **Not included:** extend of an ellipse or a conic, and dimensions on the spline.

**Cost:** one number per fit point, only for pieces; `nodes` (optional) on the entity, in the protocol (version 35) and in the file (without a new version, an older kernel rejects it). `cut.rs` loses its case distinctions per kind in split and trim.

## A point on the spline

A point is held on every curve of a sketch by `PointOnCurve`, a spline among them, in a planar and in a 3D sketch. The sketcher adds it where the pointer snaps to the spline.

**Principle:** the spline is no carrier that is known in closed form, as a straight line or a circle is, so the condition is taken at the foot of the point on the curve as it lies in this step of the solve, and it says how it changes with the point and with every point of the spline (`OnMovingCurve` in the solver, `MovingCurve` for the curve). With the way w from the foot to the point and the unit tangent t there, w × t is zero: one equation in the plane, two in space, as for a fixed curve. The parameter of the foot is no unknown.

| Case | Rule |
|---|---|
| the point lies beyond an end | it is held on the tangent there, as on a fixed curve |
| closed spline | the foot runs on over the place where it closes |
| the spline passes one position twice, or runs close by itself | the foot is sought from where the point lay before the edit, so the point stays on its branch |
| a point the spline runs through anyway (a fit point) | the relation holds already and takes no freedom |
| split, trim | the relation goes to the piece that runs through the point, and goes away where none does |
| a point cut off with a part of the spline | nothing holds it: a spline has no carrier beyond its ends, so its tangent there says nothing of the part that went |
| insert a point, raise the degree, convert | the relation stays |
| another curve is cut by or extended to the spline | its new end is held on the spline |
| the spline crosses itself and is cut there | the end is no point held on it: the piece ends there |

**Cost:** per evaluation the curve built once from its points and its change with them (O(n²) for n fit points, O(n) for control points), and a search of the foot from the place where the point lay before the solve.

## Extension

**Goal:** Extend takes an open spline of either kind as it takes a line or an arc: the end nearest to the click grows up to the curve of the second click.

**Principle 1: the drawn part keeps its shape.** The spline is the same curve over its old range, and what is new joins it with the same tangent and the same curvature. So the extension is a piece (principle 1 of Pieces) of a longer curve.

**Principle 2: beyond its end the spline runs on until it is straight, then straight ahead** (`Nurbs::prolonged`). With the derivative D and the second derivative E at the end, E fades linearly to zero over the length ℓ of the parameter, the smaller one of the width of the last knot interval and |D| / |E|. The direction then changes by at most 30° in total, and the curve is regular however the end is bent. From a natural end the spline goes straight on at once.

| Rule considered | Why not |
|---|---|
| the last polynomial piece goes on | a cubic turns away and grows without bound; where it meets the other curve has nothing to do with what is seen at the end |
| the continuation every open NURBS curve has beyond its knots (E fades over the last knot interval, however long) | it depends on the parametrization: where the curve slows down towards its end, as with a short handle, it folds back and meets nothing ahead |
| straight on from the end | the curvature jumps at the old end, which a surface over the curve shows as an edge in its reflections |
| on the circle of curvature | it comes back on itself and misses most of what lies ahead |

**Principle 3: the spline gets a new end point; its old one stays where it is.** A line and an arc keep their end point, which moves, as the shape between their ends is given by the ends. A fit point is part of the shape of a spline: moved, it would change the drawn part.

| At the end | Becomes |
|---|---|
| fit point of a spline through points | stays an inner fit point, with what is said of it |
| last control point of a spline by control points | goes with the relations on it, unless something else is on it: then it stays as a point where it is |
| place where the prolongation becomes straight, if the new end lies beyond it | a further fit point of a spline through points |
| natural end | the new end is natural |
| handle of the end | the new end has a handle of its own, with the derivative there; the old one and its leg go, with the relations on them |
| new end | held on the other curve by `PointOnCurve` where that takes it, as with a line; on a point of the other curve that lies there, it takes that point |
| spline of a pattern | the edit makes the instance the user's own first ([sketch-mirror-pattern.md](sketch-mirror-pattern.md), principle 5) |

An intersection of the spline with the other curve within its old range is not an extension. If the prolongation meets the other curve several times, the first place counts.

**Cost:** one Bernstein extraction per knot interval, one intersection of two curves and one blossom per new control point. A spline by control points of the degree p ≥ 3 gains 2 · (p − 2) control points, half of that where its end does not bend or the new end lies before the straight stretch.

## Measurement of the parametrization

Compared with the B-splines that CADFS writes into the STEP files of the library (control points against our own, invariant under motions of the plane, script in the course of this work). Candidates: chord length, centripetal, uniform; ends natural or third derivative zero; periodic.

| Kind (first 120 programs of the 542) | splines | centripetal exact (< 10⁻⁹ mm) | another candidate exact |
|---|---|---|---|
| open with derivatives | 219 | 81 (18 of them two-point splines, for which every parametrization is the same) | only for two-point splines |
| open without derivatives | 21 | 8 (natural ends) | none |
| closed | 51 | 31 (periodic) | none |

The other splines find no curve with the same number of control points in the STEP file: their edges are split in the result or belong to no body. For every curve found, centripetal with natural or given ends matches to 10⁻¹³ mm; the derivatives are derivatives with respect to the parameter normalized to [0, 1] (second control point = P₀ + D₀ · t₁ / 3).

## Measurement in the library

The 542 parts whose first reason was `skFitSpline` (results of `5997914a`), built with `library run --ids` outside `kernel/library`:

| Result | before | spline entity and extrude | + revolve | + intersections in the plane, self-intersection |
|---|---|---|---|---|
| Correct | 0 | – | 173 | 212 |
| Unsupported | 542 | – | 225 | 189 |
| FeatureFailed | 0 | – | 68 | 64 |
| ReferenceFailed | 0 | – | 36 | 39 |
| Invalid | 0 | – | 23 | 19 |
| TranslationFailed | 0 | – | 8 | 7 |
| Built | 0 | – | 5 | 6 |
| Bug | 0 | – | 4 | 4 |
| Timeout | 0 | – | 0 | 2 (two parts of 60 to 70 s, above the limit under load) |

The new first reasons of the parts that are not correct (last column): Unsupported mostly `shell` (24), `region query makeQuery CAP_FACE` (18), imprint queries by the order of intersections (17) and with several regions (17), `skText` (15), `face query makeQuery IMPRINT` (14), `extrude surfaceEntities` (11), `transform` (9); FeatureFailed mostly sweep `NotNormalToPath` (12) and `UnsupportedPath` (10) along splines, fillet `TooBig` (8), sketch `Degenerate` (6, fit points within the linear resolution); Invalid 19 extrudes whose area sensitivity does not converge (see below); ReferenceFailed are STEP files of the reference that the import does not read.

## Open points

- Done (11-22): the area sensitivity (`area_sensitivity`, tolerance of the area in the comparison of the library) did not converge on extrusions of splines with inflection points. The cause was not the kink of the density √(2·(κ₁² + κ₂²)) along the inflection lines alone, but the rule of the quadrature, which checked every cell against its share of the target by area: at a line with a kink this needs cells inversely proportional to the target (a smoothing of the density only shifts this), and the absolute target of 1% of the diagonal demanded of a spline that runs back and forth (S up to 80 times the diagonal) digits nobody reads. Now the target bounds the sum of the error estimates, and S is computed to 1% of itself. Rule, cases and measurement: [quadrature.md](quadrature.md). 37 of the 48 parts are correct, the rest fail at the reference or at other blocks.
- Done: the sweep along a spline takes a profile that is not perpendicular to the path and a spline whose tangent turns however far ([sweep.md](sweep.md), rule 3 and section 7); a spline that brings the profile back to itself is refused with `MeetsItself` (section 8 there).
- A procedural surface of revolution of its own would replace the approximation across, but costs a new surface type in every algorithm.
- Two splines that lie almost on each other and only diverge toward one end (a spline and the same one without its last point): the general path without a sign does not decide the section (`Sketch.IntersectionFailed`). A signed distance from a spline would need the projection; open.
- Projection of B-spline edges of the model into a sketch (`Convert`) as a spline.
- A spline outside the sketch gives it its points and its pierce points, but no projection: [sketch-outside.md](sketch-outside.md).
- Constraints on the spline (point on curve, tangent at the ends via the derivative) and derivatives as handles in the sketcher; the tool in the sketcher sets only fit points (natural ends). Built in [space-curves.md](space-curves.md): handle points, splines by control points, G2 and G3, the bridge, and tangent and perpendicular at an end of a spline through points (principle 11). A point on the spline: see above. Open: tangency away from its ends.
- Bugs among the 542: projection onto a sweep surface with unbounded range (2, `Sweep Internal.Unspecified`), loft (1), classification in the mirror (1).

## Measurement of the pieces

On the spline through (−30, 0), (0, 30), (30, 0), split at 10, 20 and 35% of the parameter (bug report 2026-11-24-192723): with the parameters of the original the piece deviates by 10⁻¹⁴ mm, with new centripetal parameters by 0.56, 1.19 and 2.45 mm.

## Measurement of the moved parameters

Largest distance of the curve from the polygon of its fit points, over about 3,400 random splines of 4 to 7 points in a square of 100 mm, each with a point inserted near one of its own and that point then dragged elsewhere. An interval changes by the change of its chord to the power given:

| Parameters after the drag | largest distance |
|---|---|
| as they were (power 0) | 833 mm |
| power 0.5 | 84 mm |
| power 1 (principle 4) | 23 mm |
| centripetal, taken anew | 12 mm |

Taken anew they swing out the least, but the curve would jump with the first movement after an insert or a split, from the shape it was to keep to another one.
