# The sketches of the earlier application

Status: rule and tables; the column "Built" says what the translation does today. Decided while building, to be confirmed by the user (see [fwpart-compatibility.md](fwpart-compatibility.md)).

## Goal

A sketch of a part file of the earlier application opens as a sketch of this kernel that the user edits as before: the same geometry, held by the same constraints and dimensions, a dimension that followed an expression still following it.

## Principle

**A sketch is translated as it is stored: its geometry where the old regeneration solved it, and every condition the old solver held as the constraint of this kernel that holds the same condition.** The constraints are not added by edits, which would start a spline anew for a continuity: the translation writes them into the content of a stored sketch of this kernel (points, entities, constraints by name), and the kernel reads it as it reads a file, without a solve. The sketch is solved when its feature regenerates; a solved old sketch is a solution here, so nothing moves beyond what the old solver left open ([Measured](#measured)).

**A sketch is translated with all its conditions or not at all.** A condition without a counterpart in the tables below makes the sketch unsupported, and the translation of the part ends before it ([where a translation ends](fwpart-compatibility.md#where-a-translation-ends)). A sketch that came without one of its constraints would look complete and deform differently under the first edit; a translation that ends says what is missing.

What the old solver held, completely:

1. the points it did not solve (`fixed`): the origin, and the points of what follows the model;
2. the radius of a circle or an ellipse that follows the model;
3. the constraints of the sketch, its relations and its dimensions;
4. per arc, that both its ends lie on one radius. An arc of this kernel is built on its centre, start, middle and end and holds this by itself.

What the old regeneration did before it solved is no condition of the solver and is translated on its own: it evaluated the expressions of the dimensions ([Dimensions](#dimensions)), and it moved what follows the model to where the model is ([What follows the model](#what-follows-the-model)).

## Points

| The old sketch | This kernel |
|---|---|
| a point | a point at its solved place, carried through space from the old frame of the sketch into the frame this kernel gives the sketch on the same plane |
| two points related by `coincident` or `concentric` | one point: this kernel holds two points together by making them one. It lies where the first fixed point of the group lies, else its first point |
| two points within the join distance (the smallest edge the kernel builds, 10⁻⁴ mm) | one point, so that the regions close where the old profiles closed |
| in a planar sketch, a free end of a curve (one no other end of a curve shares) within the gap of the old profile (1 µm) of the end of another curve | the place of the nearest such end, with every point at its place: the old profile ended the curve there. Free ends of lines go first, then those of other curves, each in the order of the file, and a joined end is no longer free; a curve whose free end lies within the gap of its own other end stays as it is. An end on the inside of another curve counts as free, where the old profile split that curve at it (*decided while translating old files, to be confirmed by the user*) |
| the origin `O`, where its place is the origin of this kernel's frame | the origin of the sketch |
| a fixed point (`fixed`), also the origin where it lies elsewhere | the point, held by `Fix` |
| an inner control point of a spline | a point of its own, also where another point lies: only ends join by their place |

An old point is one point of this kernel, whatever names it: an entity built on it, a constraint, a leg of a control polygon. The middle of an arc and the end of the second semi-axis of an ellipse are points of this kernel alone; no old point is one of them.

A constraint names a point by its id, by a point entity (its point), or by a circle, an arc or an ellipse (its centre): "a point" in the tables below.

## The axes

The earlier kernel and this one give a sketch on the same plane frames by rules of their own. The points are carried through space, so the geometry does not depend on the frames; "horizontal" and "vertical" do.

| The old x axis lies | `horizontal`, `hdist` | `vertical`, `vdist` |
|---|---|---|
| along the x axis of this kernel's frame, either way | Horizontal | Vertical |
| along its y axis, either way | Vertical | Horizontal |
| along neither | none | none |

The axes are compared over the size of the sketch: the angle between them times the largest distance of a point from the origin stays within the linear resolution.

The frames of the three base planes and of every plane whose normal lies in a base plane differ by quarter turns; only a plane tilted against all three axes, or a plane feature whose own rule sets its x axis, gives the third row. A sketch that has no `horizontal`, `vertical`, `hdist` or `vdist` does not depend on the axes and is translated on any plane.

## Constraints of a planar sketch

| Old constraint | It names | Constraint of this kernel | Built |
|---|---|---|---|
| `coincident`, `concentric` | two points | the two are one point ([Points](#points)) | yes |
| `horizontal`, `vertical` | a line, or two points | Horizontal or Vertical of a line or of two points, by [the axes](#the-axes) | yes |
| `pointOnLine` | a point, a line | Point on Curve | yes |
| `pointOnCircle` | a point; a circle, an arc or an ellipse | Point on Curve | yes |
| `midpoint` | a point, a line | Midpoint | yes |
| `parallel`, `perpendicular`, `collinear` | two lines | Parallel, Perpendicular, Collinear | yes |
| `equal` | two lines | Equal Length | yes |
| `equal` | two of circle and arc | Equal Radius | yes |
| `symmetric` | two points, a line | Symmetric | yes |
| `tangent` | two of line, circle and arc | Tangent: at the point the sketch puts on both, else anywhere, on the side the solved sketch has it | yes |
| `g1`, `g2`, `g3` | an open spline by control points; a line, an arc or an open spline by control points that an end of the spline is an end of, or on which `onCurve` holds that end | Tangent, Curvature Continuous, G3 | yes |
| `tension` | a spline by control points and one of its ends | Distance Ratio: the first leg at that end over the chord between the ends, in as many parts as the degree | yes |
| `onCurve` | a point; a line, an arc or an open spline by control points; a fraction strictly between 0 and 1 | Curve Fraction | yes |
| `fix`, `pierce` | a point | Fix | yes |
| `distance` | two points | Distance of two points | yes |
| `hdist`, `vdist` | two points | Horizontal or Vertical Distance, by [the axes](#the-axes) | yes |
| `pldist` | a point, a line | Distance of a point from a line | yes |
| `radius`, `diameter` | a circle or an arc | Radius, Diameter | yes |
| `radius` | an ellipse | Distance of two points: its centre and the end of its second semi-axis, which is what the old dimension measured | yes |
| `angle` | two lines; 0° to 180° | Angle, of the sector of the two lines that has the value in the solved sketch ([The angle](#the-angle)) | yes |
| `raddiff` | two of circle and arc | none: [sketch-radius-difference.md](sketch-radius-difference.md) | no |

The kinds of the two tables are those the old solver of each sketch knew; a kind of the 3D sketch in a planar sketch, or the reverse, has no counterpart. Every other combination has none either: `equal` of a line and an arc (the old solver compared a length with a radius), `equal` or `tangent` with an ellipse, a continuity with a circle, an ellipse or a spline through points, `diameter` of an ellipse, an angle outside 0° to 180°, a kind of constraint the old solver did not know.

Two cases follow from the points and entities being those of this kernel:

- A relation between two points that are one point here (`horizontal`, `vertical`) holds nothing and is left out; a dimension between them has no counterpart.
- A constraint on an entity that has no curve here (a line whose ends are one point) has no counterpart.

A leg of the control polygon of a spline (`leg`) is the leg this kernel makes between the same two control points; a constraint that names it names that one.

What the kernel's constraint leaves open that the old one held: with `g2` or `g3` at an end, the old `tension` also held the third and fourth control point at two and three times the first leg along it. The bridge of this kernel holds the first leg only ([space-curves.md](space-curves.md)); the further points stay where the old sketch solved them and are free along the tangent.

### The angle

The old angle held the angle from the first line to the second, each turned by its sign (`s1`, `s2`), at the value or at the value less 180°: the solver kept the branch it started on. The angle of this kernel measures the angle between the directions of the two lines, or with `supplementary` the angle to the reverse of the second, and keeps the sense of rotation it finds. Of these two sectors exactly one has the old value in a solved sketch (both at 90°); the translation takes that one, at a tie the angle between the directions. The signs of the old file say nothing more: they choose the same two sectors.

## Constraints of a 3D sketch

| Old constraint | It names | Constraint of this kernel | Built |
|---|---|---|---|
| `coincident` | two points | the two are one point | yes |
| `alongX`, `alongY`, `alongZ` | a line, or two points | Horizontal, Vertical, Depth of a line or of two points: the frame of a 3D sketch is the world in both kernels | yes |
| `parallel`, `perpendicular`, `collinear` | two lines | Parallel, Perpendicular, Collinear | yes |
| `pointOnLine` | a point, a line | Point on Curve | yes |
| `midpoint` | a point, a line | Midpoint | yes |
| `equal` | two lines | Equal Length | yes |
| `equal` | two arcs | Equal Radius | yes |
| `corner` | a point, two lines | Point on Curve on each line, as the fillet of this kernel holds its corner | yes |
| `fix` | a point | Fix | yes |
| `distance` | two points | Distance of two points | yes |
| `radius` | an arc | Radius | yes |
| `angle` | two lines; 0° to 180° | Angle, of the sector that has the value | yes |
| `tangent` | a line and an arc that share an end | Tangent | yes |
| `g1`, `g2`, `g3`, `tension`, `onCurve` | as in a planar sketch | as in a planar sketch | yes |
| `tangent` | a line and a spline through points that share an end | Tangent of the line and the leg of that end of the spline ([The tangent of a line and a spline](#the-tangent-of-a-line-and-a-spline)) | yes |
| `onPlane` | a point or a line; a plane | none: a plane of a 3D sketch of this kernel is a plane of its frame or one taken from the model | no |

### The tangent of a line and a spline

The old 3D sketch held no equation for the `tangent` of a line and a spline through points: the relation shaped the curve of the spline. Where an end of the line is an end of the spline (by the ids of the points), the old curve left that end along the line, continued beyond the shared point, at the speed 1 by its parameter, the chord length (the cubic spline through the points clamped there instead of natural); of several such relations at one end the last in the order of the file shaped it. The direction follows from the points of the line and the speed from the points of the spline, so the file holds the whole curve.

This kernel's spline takes a derivative at an end by its handle, D = 3 · (H − P), and keeps a relation of direction of the end as the relation of its leg ([space-curves.md](space-curves.md), principle 11). So:

| The old sketch | This kernel |
|---|---|
| an end of an open spline through points that a `tangent` with a line shaped | a handle where the end gets the old derivative by the parameter of the kernel, the chord length over the whole: L times the unit vector along the line, L the sum of the chords; the kernel makes the leg from the end to it |
| the `tangent` | Tangent of the leg and the line, which share the end: the leg held along the line, so the spline leaves the end in the old direction |
| a `tangent` that shaped no end: the line ends at no end of the spline (the old solver refused it), a later `tangent` shaped the end, or the sketch is planar (its old curve did not read the relation) | none |

What this kernel leaves open that the old one held: the speed at the end. The handle stays where it is when the points move, as the nodes do, where the old curve took the speed anew from the chords; the leg can be dimensioned to hold it.

## Dimensions

A dimension has the value of the file, in the unit of its kind: a length in mm, an angle in degrees, a ratio or a fraction plain. A dimension without a value is malformed.

A dimension given by an expression (`expr`) follows it: the expression as it stands (the grammar of the earlier application is the language of this kernel) and its value under the variables of the part, as the kind of the dimension takes it. The old regeneration evaluated every expression before it solved the sketch, so the solved places meet the value of the expression, not a stale value of the file. An expression without a value failed the old sketch; the rule of a feature that did nothing in the old part applies.

The place of the label of a dimension (`offset`) is not translated: this kernel places a label until the user moves it.

## What follows the model

An old sketch refers to the model in three ways. The old solver saw each as fixed geometry; the old regeneration moved it to the model before every solve.

| The old sketch | It followed | Today | The counterpart |
|---|---|---|---|
| a point with `ext` | the end of an edge, the centre of a circular edge | fixed where it is (`Fix`) | Convert of the vertex or the edge |
| a line or a point entity with `ext` | an edge, the end of an edge (reference geometry for a dimension) | its points fixed | Convert of the edge |
| a circle with `ext` | a circular edge | its centre fixed, its radius held by a Radius dimension with the radius it has | Convert of the edge |
| an entity with `from` (Convert Entities) | an edge, or a curve of another sketch | its points fixed | Convert of the edge or the curve |
| a circle or an ellipse with `from` | the same | as a circle with `ext`; of an ellipse the second semi-axis held by the distance of its centre from the end of that axis | Convert |
| `pierce` | where a curve of another sketch, a curve feature or an edge crosses the plane | the point fixed (`Fix`) | Intersection of the curve |
| an entity `ref` of the kind edge (a 3D sketch's Convert Entities, the curve of the edge kept as `curve`) | an edge | built: the Convert of the edge; its old points (`pts`) are the points the Convert yields where they lie, and the entities that end there share them | Convert of the edge |

Until the counterpart is built, such geometry stays where the old regeneration put it and no longer follows the model, and what holds it shows in the sketch: a Fix per point, a dimension per radius. This is the largest open point of the sketches: [Open](#open).

## Measured

Every sketch of the 639 files of the corpus that lies on a standard plane or is a 3D sketch, translated on its own (1229 sketches, 778 with constraints): 1207 are built with all their conditions, none is refused or over-constrained by this kernel; 19 are 3D sketches with a reference to the model, which the geometry does not translate either, and 3 held the tangent of a line and a spline through points, which is translated since (see [The tangent of a line and a spline](#the-tangent-of-a-line-and-a-spline)). Among the constraints of this kernel that hold them, 2127 are the Fix of a point the old solver did not solve.

In 28 sketches a point moves by more than 10⁻⁶ mm when this kernel solves, at most by 3 · 10⁻⁴ mm. They hold an arc tangent to a line whose touching point is an end of the arc held on the line. The old solver wrote this tangency as the distance of the centre from the line, which leaves the touching point open to the square root of its residual; this kernel writes it at the point, radius across the line, and closes it.

The axes, over the located corpus (the frames the earlier kernel wrote for 1833 sketches): 1417 old frames have the axes of this kernel's frame, 411 have them swapped, 3 are turned otherwise, and none of those three holds a `horizontal`, `vertical`, `hdist` or `vdist`. No sketch of the corpus loses its translation to the axes.

## Open

1. **What follows the model** (built for the entity `ref` of an edge) becomes derivations of this kernel (Convert, Intersection), read with the sketch as stored content: the derivation with its sources, and what it yields at the old places, which the sketch feature brings up to date. It needs each reference resolved (the located middle of the edge, the entity of the other sketch) and the old points and entities matched to what the derivation yields.
2. **A sketch turned in its plane:** `horizontal`, `vertical`, `hdist` and `vdist` on a plane where the old axes are not the axes of this kernel need a sketch whose axes are set, a feature of this kernel to be designed.
3. **The radius difference** (`raddiff`), [sketch-radius-difference.md](sketch-radius-difference.md).
4. **Planes in a 3D sketch** (`onPlane`).
5. **Labels of dimensions.**
