Status: approved by the maintainer session, to be confirmed by the user; being built. Built are Sketch Chamfer, the relation Equal distance and the area of a curve with weights; Conic is not.

# Sketch Chamfer and Conic

This document specifies two tools of the sketcher: **Sketch Chamfer** cuts the corner of two lines, **Conic** draws an arc of an ellipse, a parabola or a hyperbola by its ends, its end tangents and its fullness. Sketch Fillet, whose corner the chamfer shares, is in [space-curves.md](space-curves.md); the splines are in [sketch-spline.md](sketch-spline.md), the conic cross section of a fillet, which has the same curve, in [conic-fillet.md](conic-fillet.md); Mirror and Pattern are in [sketch-mirror-pattern.md](sketch-mirror-pattern.md). How the code is documented is in [writing-docs.md](writing-docs.md).

## Decisions to confirm

The maintainer session decided these; the user has not confirmed them yet.

1. **`EqualDistance`**, a new relation between two pairs of points, holds the equal chamfer (principle 2 of Sketch Chamfer).
2. **`Rho`** is a dimension kind of its own (principle 3 of Conic).

Two more, on Trim and on deleting, are in [sketch-mirror-pattern.md](sketch-mirror-pattern.md).

## Sketch Chamfer

### Goal

A click on the corner of two lines cuts it by an equal distance, by two distances, or by a distance and an angle. The numbers are dimensions that the user edits afterwards and that take expressions, and what was dimensioned to the sharp corner stays so.

### Principle

**1. A chamfer is a line between a point on each of the two lines, held by its distances from the sharp corner.** The corner stays as a point on both supporting lines (`PointOnCurve`), as for Sketch Fillet; the lines are shortened to the ends of the chamfer. The two numbers take away the two degrees of freedom the two new points bring, so a free corner has as many as before: measured 6 before and 6 after for each of the three ways.

| Way | First number | Second |
|---|---|---|
| equal distance | distance from the corner to the end on the first line | that the end on the second line is as far from the corner |
| two distances | the same | distance from the corner to the end on the second line |
| distance and angle | the same | angle between the first line and the chamfer, inside the triangle that is cut off |

**2. Equal is a relation, not a second number.** With an equal distance there is one dimension to edit and a sign on the other side that says it is as long. No relation says today that two distances between points are equal: `EqualLength` takes lines. The new geometric constraint `EqualDistance { a, b, c, d }` holds |b − a| = |d − c|; its equation is that of `DistanceRatio` with the ratio 1. The alternative without a new kind is `DistanceRatio` itself: it would show the user a dimension "1" beside the corner that says nothing about a chamfer. Whoever wants two distances afterwards deletes the relation and adds a dimension. It is a relation like the others for the user: it has a name in both languages and a badge in the middle of each of the two distances it holds, and is listed with each of its points and removed like every relation.

**3. What a corner is, is decided in one place.** Finding the partner of an end that only lies on another one, merging the two, the two segments at the corner, the check that they form a corner, and shortening them to their new ends are common to fillet and chamfer. They move from `fillet.rs` to `corner.rs`, and each of the two keeps what is its own: where the ends lie and what holds them.

**4. Lines only.** The numbers of a chamfer are measured along a straight side from the sharp corner. On an arc the distance from the corner would be a chord, not the length that is cut off, and the angle would have no line to lie at. A drawing gives no meaning to either that a user could rely on, so an arc is refused by its name instead of getting one of them. A line that meets an arc is cut by drawing a line and trimming.

### Cases

| # | Case | Result |
|---|---|---|
| 1 | two lines at a shared end, or at two ends on each other that nothing else uses | the chamfer; the two ends are merged first, as for the fillet |
| 2 | in a 3D sketch | the same, in the plane of the two lines |
| 3 | both lines construction geometry | the chamfer is as well |
| 4 | an arc or another curve at the corner, a third entity, an end alone | refused, naming it; construction geometry beside two drawn lines is no third entity: it stays at the sharp corner, as the diagonals of a rectangle about its centre do |
| 5 | a line of a derivation | refused (`Derived`) |
| 6 | a line straight on or back | refused: no corner |
| 7 | a distance not shorter than its line | refused, naming the line that would vanish |
| 8 | an angle that leaves no triangle with the angle of the corner | refused, naming the second line |
| 9 | the corner is dimensioned or a neighbour is mirrored about it | the point stays, with everything on it |
| 10 | a line has an equal length, or a point held in its middle | the relation stays, under its name, that of the line up to the sharp corner (`EqualDistance` between its ends, for a middle the point on the line as well): a polygon stays regular when its corners are cut |
| 11 | the corner of a pattern | on a seed in every instance, on an instance only there ([sketch-mirror-pattern.md](sketch-mirror-pattern.md)) |

### Errors

`OutOfRange` for a distance or an angle that is not above 0 or not finite, or an angle above half a turn; `WrongEntityKind`, `Derived` and `Degenerate` as in the table. No new kinds.

### Cost

As Sketch Fillet: O(n log n) in the point references to find the partner of an end, constant time for the construction, one solve.

### Data

- `SketchEdit::Chamfer { corner: SketchRef, first: SketchRef, size: ChamferSize }` with `ChamferSize::{ Equal, Distances, DistanceAngle }`, module `chamfer.rs`. `first` is the line the first number belongs to: the kernel does not guess it. It creates the line, its two ends, then the two `PointOnCurve`, the first dimension and what holds the second end.
- `GeometricConstraint::EqualDistance`; `SketchOp::Chamfer`, `ConstraintSpec::EqualDistance`. File: the new constraint, as an optional variant an older kernel refuses.
- **In the sketcher:** the tool beside Sketch Fillet. The page has the way, its numbers and *Swap sides*, as the chamfer of an edge. Over a corner of two lines the kernel previews the chamfer with its dimensions, so that the user sees which number is where; the first line is the one the pointer is nearer to. A corner with an arc or a curve of the model is not marked, and a click on it says why it stays, as for the fillet. The preview takes the corner from its two lines, so the tool keeps the corner it is on until the pointer leaves it (`corner.ts` of the UI, for both tools).

## Conic

### Goal

The sketcher draws an arc of a conic by its two ends, the point where its end tangents meet and how full it is, as surfaces and profiles with a given run at their ends need it. It is exact, its fullness is a dimension, and it can do what the other curves of the sketch can.

### Principle

**1. A conic is four points.** Its start S, its end E, its apex A, where the tangents at S and E meet, and its shoulder P. The shoulder lies on the median of the triangle, from the middle M of the chord to the apex: P = M + ρ · (A − M). The fullness ρ (rho) in (0, 1) is thereby not stored but measured, as the radius of an arc: below 0.5 the curve is an arc of an ellipse, at 0.5 of a parabola, above of a hyperbola. This is the ρ of the conic fillet.

**2. The solver keeps the shoulder on the median,** one equation, (P − M) × (A − M) / |A − M| = 0. A conic so has seven degrees of freedom in the plane: six of its triangle and its fullness.

**3. The fullness is a dimension of its own,** `Rho { conic, value }`, plain and in (0, 1), as the opening angle is the dimension of an arc: (P − M) · (A − M) / |A − M| − ρ · |A − M| = 0, a length like every residual. `DistanceRatio` would need the middle of the chord as a point of the sketch, for which nobody has another use.

**4. The curve is the rational quadratic Bézier curve** with the control points S, A, E and the weights 1, ω, 1, ω = ρ / (1 − ρ): `Curve::Nurbs`, exact, over [0, 1]. Everything that takes the curves of a sketch takes it as it takes a spline.

**5. A piece of a conic is a conic.** The part of the curve between two parameters is a rational quadratic again (`NurbsCurve::piece`) with weights w₀, w₁, w₂; its apex is its middle control point, and its fullness ω′ / (1 + ω′) with ω′ = w₁ / √(w₀ · w₂). Checked for ρ from 0.02 to 0.98: the shoulder of the piece lies within 5 · 10⁻⁹ mm of the original.

**6. At its ends a conic has its tangents in its points.** A tangency at an end is a condition on the line from the end to the apex, which the solver has for lines already: with a line, an arc, a fixed curve, another conic and a spline. The higher derivatives there have closed forms, with a = A − S and e = E − S at the start: C′ = 2ω·a, C″ = 2e + 4ω(1 − 2ω)·a, C‴ = 12(1 − ω)(e − 4ω²·a). So curvature continuity and the bridge take its ends as well.

**7. The control triangle is shown** by two legs, construction lines from the ends to the apex, as the control polygon of a spline: a relation of direction or an angle at an end is one of the leg. They come and go with the conic.

### What the sketch does with it

| Operation | Conic | How, or why not |
|---|---|---|
| regions, contours, loops, profiles, snapping to intersections | yes | as `Curve::Nurbs`; needs the area below |
| dragging | yes | the curve by all points; the shoulder along the median changes the fullness |
| `Tangent` at an end it shares | yes | principle 6 |
| G2, G3 at such an end with a spline by control points; Bridge | yes | principle 6 |
| tangent anywhere else | refused, `WrongEntityKind` | no point there that the solver could take the tangent at; as for a spline |
| `PointOnCurve` | yes, on the whole conic, as on the circle of an arc | the areas of the triangles Q makes with S, A and E, as the solver has them for P: a_A(Q)² · a_S(P) · a_E(P) = a_A(P)² · a_S(Q) · a_E(Q), taken as a length by its gradient |
| `Midpoint` | refused | the middle by length has no closed form; as for the arc of an ellipse |
| `Rho` | yes | principle 3 |
| radius, equal radius, concentric, arc angle | refused | it has none |
| split, trim | yes | principle 5; two pieces that meet stay tangent there; `Rho` measures the extent of the original and goes, as `ArcAngle` does |
| extend | refused | as for ellipses and splines; only lines and arcs grow |
| fillet, chamfer at its end | refused | corners of lines and arcs, of lines |
| Mirror, Pattern | yes | four points like any others |
| 3D sketch | refused, `PlanarOnly` | the tools of the planar sketch; the equations would hold in space with one row more |
| Surface Sketch | yes, in the flat | affine, no length in it |

### What the features do with it

Expected from the code and the other documents, not tried yet. Each row is a test before Conic counts as built; a row that turns out otherwise is named in the report and here.

| Feature | Conic | |
|---|---|---|
| Extrude, Sweep, Loft, Planar Surface, Rib, thin walls | yes | as every rational NURBS curve; the conic fillet builds its bands on the same extrusions and sweeps |
| Revolve | refused, `Unsupported` | a rational curve has no surface of revolution here, as an ellipse ([sketch-spline.md](sketch-spline.md)) |
| Convert, Offset, Intersection into another sketch | yes | Convert gives a fixed curve of the exact image, which Offset moves |
| STEP | exact | a rational B-spline |

### The area of a rational curve

A region needs the area under its curves, which has no closed form for a curve with weights (`Curve::area_vector`). `SketchSegment::area` expected one and aborted the kernel, also without a conic of the sketch: Convert of a face at the end of a conic fillet yields such a curve. The segment takes the general area instead (`area_vector_over`, a quadrature where there is no closed form), to a hundredth of the width that decides the sense of a region, and a curve whose area or length does not converge is a failure of the sketch (`Degenerate`), not an abort. The sweep expected the same of the curves of its path, their crossings with the plane of the profile and their length, and fails cleanly as well. Built, before the rest.

With it, the regions of a conic with its chord and with a line across it come out right for every ρ tried (0.02 to 0.98).

### Cases

| Case | Result |
|---|---|
| start, end and apex on a straight line within the resolution | no conic: `NoShape` while drawing, `Degenerate` afterwards |
| shoulder on the chord, on the apex or beyond | the same |
| the end lies on the start | `Degenerate`: a conic is open |
| the apex on the wrong side, a conic of more than half a turn | does not exist: its end tangents would meet behind it; it is drawn as two |
| equal legs and ω = the cosine of half the angle the arc turns by | the circular arc, exact, still a conic |

### Errors

No new ones: `NoShape`, `Degenerate`, `WrongEntityKind`, `PlanarOnly` and `OutOfRange(Fraction)`.

### Cost

Four points, eight unknowns, one equation. Evaluating it is that of a NURBS curve of one span; its area an adaptive quadrature per segment where a line, a circle or a spline has a closed form.

### Data

- `EntityGeometry::Conic(ConicEntity { start, end, apex, shoulder })`, token `Conic`; `ValueConstraint::Rho`; `Shape::Conic { start, end, apex, shoulder: Vec3 }`, which puts the shoulder at the place of the median nearest to the position; `Jet::Conic`.
- Protocol: the variants in `EntitySpec`, `ConstraintSpec` and `ShapeSpec`. File: both as variants an older kernel refuses, the version stays 1.
- **In the sketcher:** the tool Conic in the panel Draw, four clicks: start, end, apex, shoulder. From the third on the kernel previews the curve, and the page shows the ρ at the pointer. The smart dimension on a conic offers its ρ, which is edited and driven like every dimension; no dimension is added by itself, as for an arc.

## Build order

Mirror (with the rule of Trim), Chamfer (after `corner.rs`), Pattern, Conic (after the area), each through all layers with its tests and its part of [features.md](features.md), each commit green on its own.

## Open points

1. **A conic by five points or tangent to three curves.**
2. **Convert to a conic entity:** a conic of an earlier sketch comes as a fixed curve; as four fixed points it would take a dimension of its ρ. A parallel projection keeps ρ, so it could.
3. **Revolve of a rational curve,** which would serve the ellipse as well.
4. **Conic in the 3D sketch.**
