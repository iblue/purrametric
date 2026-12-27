Status: approved by the maintainer session, to be confirmed by the user; built (Sketch Chamfer, the relation Equal distance, the area of a curve with weights, Conic).

# Sketch Chamfer and Conic

This document specifies two tools of the sketcher: **Sketch Chamfer** cuts the corner of two lines, **Conic** draws an arc of an ellipse, a parabola or a hyperbola by its ends, its end tangents and its fullness. Sketch Fillet, whose corner the chamfer shares, is in [space-curves.md](space-curves.md); the splines are in [sketch-spline.md](sketch-spline.md), the conic cross section of a fillet, which has the same curve, in [conic-fillet.md](conic-fillet.md); Mirror and Pattern are in [sketch-mirror-pattern.md](sketch-mirror-pattern.md). How the code is documented is in [writing-docs.md](writing-docs.md).

## Decisions to confirm

The maintainer session decided these; the user has not confirmed them yet.

1. **`EqualDistance`**, a new relation between two pairs of points, holds the equal chamfer (principle 2 of Sketch Chamfer).
2. **`Rho`** is a dimension kind of its own (principle 3 of Conic).
3. **Conic takes four clicks** (start, end, apex, shoulder), and **no dimension is added by itself.**
4. **A conic keeps its fullness when its triangle moves** (principle 8), and a drag of its shoulder keeps the triangle.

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
| 5 | a line of a derivation; two lines of the user at a corner where lines of a derivation end as well, e.g. the boundary of the Faces of a Surface Sketch | refused, naming the line that is taken from the model (`Derived`): it follows the model, and no tool cuts it. As construction geometry beside two drawn lines it is no third entity, as in case 4 |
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

**3. The fullness is a dimension of its own,** `Rho { conic, value }`, plain and in (0, 1), as the opening angle is the dimension of an arc: l · ((P − M) · (A − M) / |A − M|² − ρ) = 0, with l the length of the median where the solve starts, so that the residual is a length like every other. The row measures the fraction itself. Written as (P − M) · (A − M) / |A − M| − ρ · |A − M| it also holds for a median of no length, and two different fullnesses on two instances of a pattern were solved by shrinking the conics to nothing. `DistanceRatio` would need the middle of the chord as a point of the sketch, for which nobody has another use.

**4. The curve is the rational quadratic Bézier curve** with the control points S, A, E and the weights 1, ω, 1, ω = ρ / (1 − ρ): `Curve::Nurbs`, exact, over [0, 1]. Everything that takes the curves of a sketch takes it as it takes a spline.

**5. A piece of a conic is a conic.** The part of the curve between two parameters is a rational quadratic again (`NurbsCurve::piece`) with weights w₀, w₁, w₂; its apex is its middle control point, and its fullness ω′ / (1 + ω′) with ω′ = w₁ / √(w₀ · w₂). Checked for ρ from 0.02 to 0.98: the shoulder of the piece lies within 5 · 10⁻⁹ mm of the original.

**6. At its ends a conic has its tangents in its points.** A tangency at an end is a condition on the line from the end to the apex, which the solver has for lines already: with a line, an arc, a fixed curve, another conic and a spline. The higher derivatives there have closed forms, with a = A − S and e = E − S at the start: C′ = 2ω·a, C″ = 2e + 4ω(1 − 2ω)·a, C‴ = 12(1 − ω)(e − 4ω²·a). So curvature continuity and the bridge take its ends as well. With T the unit tangent there, N the side to which the conic bends, a the length of the leg and E − S = x·T + y·N, the curvature is κ = y / (2ω²a²) and its change by the length κ′ = 3κ²(2ω²a − x) / y. So a curvature is a matter of the fullness alone, ωa = √(y / 2κ), and with its change one number is left open: x = y / (κa) − κ′y / (3κ²) for any length of the leg. Two conics that meet can agree in the change with every corner where it is, at κ = (1/a₁ + 1/a₂) / (x₁/y₁ + x₂/y₂), where the angles of their chords to the tangent add up to less than two right angles. A conic is never straight, so no line runs on into it with its curvature; and in the change of the curvature an arc runs on into it only at a vertex of the conic, x = 2ω²a.

**7. The control triangle is shown** by two legs, construction lines from the ends to the apex, as the control polygon of a spline: a relation of direction or an angle at an end is one of the leg. They come and go with the conic. At its end the conic runs along its leg: where the pointer cannot aim them apart (two pixels), it means the conic, for every tool and for the snap, and a leg is extended only where the pointer means it alone. The legs of a spline are treated alike.

**8. The shoulder goes with its triangle.** The solve moves every point as little as it can, and the equation of a conic keeps the shoulder on the median, not at a fraction of it. Moved by themselves, the ends and the apex would therefore change the fullness with every edit, and an apex that comes near the chord would pass the shoulder. So what is kept small for a shoulder is its way from its place in the triangle (`shoulder.rs`): the solutions are the same, the closest one is that with the fullness the conic had. Where something asks for another fullness (its dimension, a point the curve has to pass), the shoulder gives way and the triangle stays: a move of the shoulder weighs 10⁻⁵ of one of a corner, and once it has moved it is let go there and the solve goes on, so that the triangle gets back what it gave way by. Without the second part a conic of 100 mm moved its ends by up to 0.06 mm at a weight of a thousandth, and an end that lay on another point no longer did. The shoulder is only that light where an equation is off by more than the linear resolution when the solve begins. Beside the end of a conic, where it touches its leg, a residual of 10⁻⁶ mm hardly depends on the fullness, and a light shoulder went a millimetre to even it out.

**9. It stays a conic of the same side.** In a solution a conic vanishes where one of the sides of its triangle does, where its apex comes to lie on the chord or on its other side, or where its shoulder leaves the way between the two. Such a solution is not taken if there is another: it is looked for along the way from the start, and from the solution with one corner of the triangle put back ([sketch-solver.md](sketch-solver.md), principles 2 and 7). That finds it nearly always, not always: where several conics hang on one another, about two edits in a thousand still turn one over that need not (`many_sequences_are_told` of `pm-sketch` counts them). Where every one leaves the shoulder outside, the change is refused with `Degenerate` and the name of the conic, a step of a drag as well: four points that give no curve would fail at the next regeneration.

### What the sketch does with it

| Operation | Conic | How, or why not |
|---|---|---|
| regions, contours, loops, profiles, snapping to intersections | yes | as `Curve::Nurbs`; needs the area below |
| dragging a corner | yes | the triangle follows, the fullness stays (principle 8) |
| dragging the shoulder | yes | it goes along the median, to the foot of the pointer, from 0.01 to 0.99; the triangle stays. Where the constraints hold the fullness, the triangle comes along instead: by a `Rho` on this conic, on its mirror image or on another instance of its pattern, or by a construction, e.g. the shoulder in the middle of a line from the middle of the chord to the apex. Like the radius of an arc, that is told by the free directions of the sketch and not by its constraints (`SketchAnalysis::is_fullness_held`) |
| dragging the curve | yes | all four points move with the pointer |
| `Tangent` at an end | yes | principle 6; the other curve has the end as its own point or by `PointOnCurve`, so a circle is taken as well; two conics touch at an end of both |
| `Perpendicular` with a line at an end | yes | principle 6: the line across the leg of that end, which lies on the line |
| G2, G3 at an end with an arc, another conic, a spline by control points or a curve of the model; Bridge from an end | yes | principle 6. Its fullness gives way first, where nothing holds it: the other curve and its own corners stay, but for the tangent |
| G2, G3 with a line | refused, `WrongEntityKind`, naming the conic | it is never straight; as for an arc |
| G2, G3 where it bends to the other side than the other curve | only where the tangent can turn so far that both bend to one side; else refused, `Degenerate` naming a conic, or `NotConverged` | a conic bends to one side alone, so none has that curvature there |
| tangent, G2, G3 or Bridge anywhere else, the shoulder included | refused, `WrongEntityKind`, naming the conic | no point there that the solver could take the tangent at; as for a spline |
| `PointOnCurve` | yes, on the whole conic, as on the circle of an arc | the signed distance from the foot of the point on the whole conic; exact, also far from the curve and beyond its ends |
| `Midpoint` | refused | the middle by length has no closed form; as for the arc of an ellipse |
| `Rho` | yes | principle 3 |
| radius, equal radius, concentric, arc angle | refused | it has none |
| split, trim | yes | principle 5; two pieces that meet stay tangent there; `Rho` measures the extent of the original and goes, as `ArcAngle` does. A cut that would leave a piece without a curve, a few micrometres that are straight within the resolution, is refused with `Degenerate`, as of an arc |
| extend | refused, `WrongEntityKind`, naming the conic | as for ellipses; only lines, arcs and open splines grow. The tool picks its end, and the click on the curve to extend it to says why it stays |
| fillet at a corner with a line, an arc or another conic | yes | the conic is cut back to the round, the sharp corner stays on it, its fullness as a dimension goes ([space-curves.md](space-curves.md), section 6) |
| chamfer at its end | refused, `WrongEntityKind`, naming the conic | lines only (principle 4 of Sketch Chamfer): along a conic the distance from the corner would be a chord as well, and it has no line for the angle to lie at. Such a corner is not marked, and a click on it says why, as of a corner with a curve of the model |
| insert a point of a spline | refused, `WrongEntityKind`, naming the conic | it is no spline; a click on it says so, as on every other curve |
| Offset | yes | a derivation, as of a spline |
| delete | yes | its legs go with it, and its points that nothing else uses |
| Mirror, Pattern | yes | four points like any others, and its legs with it |
| 3D sketch | refused, `PlanarOnly` | the tools of the planar sketch; the equations would hold in space with one row more |
| Surface Sketch | yes, in the flat | affine, no length in it. Laid on changed Faces its ends and its apex are carried as every point is, and its shoulder goes with them (principle 8) |

### What else in the sketch meets it

| Case | Result |
|---|---|
| its shoulder is a point of something else as well (the end of a line, the centre of an arc or of a circular pattern) | the shoulder goes where that asks for it, before any other point does (principle 8): the fullness changes, as in a drag of the shoulder. So a relation on an instance of a conic that is repeated about its own shoulder makes the conic flatter or fuller, although it could move as a whole; with a `Rho` on it, it does |
| its points are linked to the model, and the model moves them | the conic goes along with its fullness, also where the chord passes the place the apex had: the solution is followed from where the model held the points before |
| the model draws the point of its shoulder out of the triangle | the triangle comes along; it does not turn over |
| one of its points is merged into a point far away, e.g. the shoulder into a vertex of the model | the conic goes there with its other points, on the side of the chord it had |
| the image of a mirror | a conic with its own legs, held by its four points; mirrored again with its legs selected, nothing comes twice |
| the instances of a pattern | conics with legs of their own; a `Rho` on any of them holds all, and a second one of another value is refused (`Overconstrained`) |
| a piece is trimmed off, and something held the apex or the shoulder that is cut off | a point that did not lie on the curve is not put on the piece: its relations go, unless another entity or the model holds the point. What held an end or a point of the curve stays as `PointOnCurve`, as for an arc, unless the piece is so short that its points do not say any more how the conic runs there: of one of 14 micrometres the start of the whole, 64 mm away, lay 8 mm beside the curve through its points. By the same measure a point a relation holds on a conic that is cut goes to the first piece that still says it, and the relation where none does |
| its fullness is changed from one end of the range to the other | the triangle stays, and so does the side of the chord it lies on |
| the last click takes a point of the sketch | the conic passes through it, by `PointOnCurve`, as an arc by three points and a circle do; the corners stay |
| places offered in the view | its four points, and its intersections with other curves; no middle and no centre, for which there is no relation |
| the apex placed where two lines meet as they go on | `PointOnCurve` on each, by which the conic is tangent to both |

### What the features do with it

Every row is a test through the feature layer (`conic_sketch_tests.rs` of `pm-features`), the last one over the session (`sketch_conic.rs` of `pm-api`).

| Feature | Conic | |
|---|---|---|
| Extrude, Sweep, Loft, Planar Surface, Rib, thin walls | yes | as every rational NURBS curve; the conic fillet builds its bands on the same extrusions and sweeps |
| Revolve | one Face, named `Side` of the conic, on a NURBS Surface with the weights of the conic | as for a spline, with a pole where the conic ends on the axis ([sweep.md](sweep.md)) |
| Convert into another sketch, Offset of what it gives | yes | a fixed curve of the exact image, which Offset moves |
| Intersection of a conic with the plane of another sketch | yes | the points where the curve crosses the plane, as for every curve; a Face over a conic gives its section with the plane by Convert, as every Face does |
| STEP | exact | a rational B-spline; read back, the solid has the same volume |

### The area of a rational curve

A region needs the area under its curves, which has no closed form for a curve with weights (`Curve::area_vector`). `SketchSegment::area` expected one and aborted the kernel, also without a conic of the sketch: Convert of a face at the end of a conic fillet yields such a curve. The segment takes the general area instead (`area_vector_over`, a quadrature where there is no closed form), to a hundredth of the width that decides the sense of a region, and a curve whose area or length does not converge is a failure of the sketch (`Degenerate`), not an abort. The sweep expected the same of the curves of its path, their crossings with the plane of the profile and their length, and fails cleanly as well. Built, before the rest.

With it, the regions of a conic with its chord and with a line across it come out right for every ρ tried (0.02 to 0.98).

### Cases

| Case | Result |
|---|---|
| start, end and apex on a straight line within the resolution | no conic: `NoShape` while drawing, `Degenerate` afterwards |
| shoulder on the chord, on the apex or beyond | the same |
| the end lies on the start | `NoShape` while drawing, `Degenerate` afterwards: a conic is open |
| the apex on the wrong side, a conic of more than half a turn | does not exist: its end tangents would meet behind it; it is drawn as two |
| equal legs and ω = the cosine of half the angle the arc turns by | the circular arc, exact, still a conic |

### Errors

No new ones: `NoShape`, `Degenerate`, `WrongEntityKind`, `PlanarOnly` and `OutOfRange(Fraction)`.

### Cost

Four points, eight unknowns, one equation. Evaluating it is that of a NURBS curve of one span; its area an adaptive quadrature per segment where a line, a circle or a spline has a closed form. `PointOnCurve` takes the roots of two polynomials of degree 5 per evaluation.

A row of 100 curves over 100 chords, each chord level and of a given length, each conic with its `Rho`, in millions of instructions per call and in ms (release build, the least of 15 calls on a busy machine):

| 100 of | a changed dimension | a step of a drag | the regions |
|---|---|---|---|
| conic | 1794, 126 ms | 94, 12 ms | 103, 9 ms |
| arc by three points | 2490, 180 ms | 223, 14 ms | 12, 1 ms |
| spline by control points of degree 2 | 45, 2 ms | 7, 0.4 ms | 81, 6 ms |

A sketch without a conic costs what it did before, within 1.2 %.

### Data

- `EntityGeometry::Conic(ConicEntity { start, end, apex, shoulder })`, token `Conic`; `ValueConstraint::Rho`; `Shape::Conic { start, end, apex, shoulder: Vec3 }`, which puts the shoulder at the place of the median nearest to the position; `Jet::Conic`.
- Protocol: the variants in `EntitySpec`, `ConstraintSpec` and `ShapeSpec`. File: both as variants an older kernel refuses, the version stays 1.
- **In the sketcher:** the tool Conic in the panel Draw, four clicks: start, end, apex, shoulder. From the third on the kernel previews the curve, and the page shows the ρ at the pointer, which the kernel measures (`Sketch::fullness`, in the view of an entity as `fullness`). From the second click on the tool draws the two tangents, so that what was clicked stays in sight where the pointer sets no curve, below the chord and beyond the apex. The smart dimension on a conic offers its ρ, asked for as "Rho (0 to 1)", which is edited and driven like every dimension; the editor shows two digits, and a value that exists and is left as it is keeps all of its digits, as for every dimension; no dimension is added by itself, as for an arc. A click on a conic with the tool Bridge takes its nearer end.

## Build order

Mirror (with the rule of Trim), Chamfer (after `corner.rs`), Pattern, Conic (after the area), each through all layers with its tests and its part of [features.md](features.md), each commit green on its own.

## Open points

1. **A conic by five points or tangent to three curves.**
2. **Convert to a conic entity:** a conic of an earlier sketch comes as a fixed curve; as four fixed points it would take a dimension of its ρ. A parallel projection keeps ρ, so it could.
3. **Conic in the 3D sketch.**
