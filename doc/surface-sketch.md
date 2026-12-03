# Surface Sketch: sketching on Faces that are not planar

**Status:** signed off by the user (2026-12-04), after two revisions of the proposal of 2026-12-03. Nothing is built.

This document specifies the Surface Sketch:

- a sketch that lies on one Face that is not planar, or on several Faces joined tangentially;
- the flattening that carries the sketch onto those Faces;
- how the sketch measures on them and remembers where it lies;
- how it goes around Faces that close around the part;
- what its curves become, what a Body takes from it (Split Line, Extrude, paths and guides), and what the user sees while drawing.

The sketch itself is the planar sketch of `pm-sketch`. What a sketch takes from objects outside it is in [sketch-outside.md](sketch-outside.md), the 3D sketch is in [space-curves.md](space-curves.md), and the features that work with sheets are in [surface-features.md](surface-features.md).

## Goal

1. **Opening.** A right click on a Face that is not planar offers **Surface Sketch**. The sketch lies on that Face and on any Faces joined to it tangentially (G1) that the user adds. The user draws with every tool of a planar sketch (lines, arcs, circles, ellipses, splines, slots, polygons, texts) and with every relation and dimension. A dimension shows and holds the length on the Faces.
2. **Unwrap and Wrap.** The button **Unwrap** shows the Faces flattened, with x along u at the origin and y roughly along v, and the sketch on them as a planar sketch. **Wrap** shows them in 3D again. Both buttons change the view with an animation. Every Face that can be unrolled (planes, cylinders, cones) keeps its true lengths; only the others are distorted, as little as possible.
3. **Exact curves.** What is drawn becomes exact Curves on the Faces. A line along a cylinder becomes a line and a line around it a circle; on a planar Face every entity stays what it is. A spline appears only where no exact Curve exists.
4. **Going around.** Where the Faces go around by themselves (a cylinder, a cone, a ring of Faces), the sketch goes around them as often as the user draws it around. In 3D, that number follows from the way the pointer ran around the Faces. In 2D, copies of the Faces lie beside each other, the main one drawn differently from the others.
5. **Following changes.** When the Faces change (a radius, a refitted Surface, an added Face), the sketch stays where it was on them and solves again.
6. **The user always sees what they are doing:** which Faces they draw on, where a curve lands on the Faces, and where lengths in the flat are not lengths on the Faces.
7. **Uses.** A Body takes what is drawn. **Split Line** splits the Faces along the curves. **Extrude** raises (Add) or sinks (Remove) regions by a depth along the normals of the Faces. A sweep and a loft take the curves as paths and guides, and Convert and Pierce take them as Curves.

## Principle

### 1. A Surface Sketch is a planar sketch on the flattening of its Faces

The sketch keeps its kind. It is planar (`SketchSpace::Planar`): its unknowns are two coordinates per point in its plane, and it keeps the same entities, tools, relations, derivations, solver, analysis and file. Two things are new: it measures lengths on its Faces (section 5), and it remembers where its points lie on them (section 6).

A planar sketch lies on a plane by an affine map, its `Frame`. A Surface Sketch lies on its Faces by their **flattening** Φ: for each Face f, a map Φ_f from the parameter plane of its Surface S_f onto the plane of the sketch, (u, v) ↦ (x, y), with the inverse Ψ_f. Together these maps lay the Faces out in the plane as one piece (section 3), repeated where the Faces go around (section 4). A point (x, y) of the sketch lies on the Face f under it, at S_f(Ψ_f(x, y)).

Consequences:

- **The sketch works in the flat.** The sketch draws, snaps and solves in the flat. A line is straight there, an arc is circular, and the planar entities keep their kinds.
- **Images lie exactly on the Faces.** The **image** of an entity is, on each Face it crosses, the Curve on S_f over the PCurve Ψ_f ∘ c, analytic wherever it is one (section 8). These pieces form a chain, cut at the Edges the entity crosses. Each piece lies exactly on its Surface, however accurately Φ is computed.
- **Frame.** The frame of the sketch (`Sketch::frame`) is the tangent plane of the Faces at the origin of the sketch, the plane of the unwrapped view. Everything that places the sketch in the world asks the placement (section 14), never the frame alone.

**Not chosen:**

- **The parameters (u, v) as the unknowns.** A line in (u, v) is no line in the flat, its lengths would depend on the parameterization (radians around a cylinder, the knots of a NURBS Surface), and several Faces have no common (u, v). The parameters are the sketch's memory instead (section 6).
- **A 3D sketch with points on the Surface.** A line or an arc between two points of a curved Face leaves the Face.
- **A projection of a planar sketch along a direction.** It folds where the Faces turn away from the direction. It is the Projected Curve, a feature of its own (later).
- **The chart of the triangulation (`Chart`).** It is piecewise linear and would kink Curves at its nodes.

### 2. The flattening unrolls what can be unrolled and strains the rest as little as possible

**Rule: every Face that can be unrolled (a developable Surface: a plane, a cylinder, a cone, an extrusion, a developable NURBS Surface) is unrolled. Its flattening is its development, which keeps every length and angle on it. The Faces that cannot be unrolled take the strain, as little as possible: Φ minimizes E(Φ) = Σ_f ∫∫ ‖ε_f‖² dA over them, under the joins of section 3 and the turns of section 4.** Here ε_f = (g_f⁻¹ J_fᵀ J_f − I) / 2 is the Green–Lagrange strain, g_f the first fundamental form of S_f, J_f the Jacobian of Φ_f, and dA the element of area. Each Face counts over its parameter box. E belongs to the Surfaces, not to their parameterization: it measures how much Faces made of a thin elastic sheet must stretch to lie flat.

So true lengths hold wherever they can: on every developable Face, even among Faces that are not, and on the curves drawn there, which stay exact (section 8). Only Faces of double curvature distort.

**The origin fixes the flat's place in the plane.** E does not change when the flat is moved in its plane. The origin o, a place on the Faces (section 6), goes to (0, 0), and the direction of S_u at o goes to +x. The sketch looks at the Faces from the side they face: y = n × x, with n the normal of the Face at o. So Φ_f keeps the orientation of (S_u, S_v) on a Face along its Surface and reverses it on a Face against it.

| Face | Φ_f | Lengths |
|---|---|---|
| a plane | a motion: the plane itself, x along u | true |
| a cylinder, radius r | x = r · (u − u₀), y = v − v₀ (y reversed on a Face against its Surface), then moved | true; Φ affine in (u, v) |
| a cone, half angle α, ρ(v) = r + v · sin α | polar about the image of the apex: radius ρ(v) / sin α (the distance from the apex along the generator), angle (u − u₀) · sin α; then moved | true |
| an extrusion, a developable NURBS Surface | its development, computed | true within the accuracy |
| a sphere, a torus, every other Surface | least strain between the developable Faces around it | changed; the largest change is shown |

Developable Faces joined along a smooth Edge meet exactly: each is moved as a whole to meet the other along their shared Edge. Both developments of the Edge agree, because it has the same length on both sides and, with the same tangent plane on both sides, the same geodesic curvature.

**What the method must deliver** (the method itself is an implementation idea, below):

- **Smoothness:** Φ_f is smooth (C2) and one-to-one on every Face, and C1 across joins.
- **Proven no fold:** the Faces do not fold in the flat, which the method proves. Where it cannot, the flattening fails with `FlatteningFolds`.
- **Accuracy:** the development where it has no closed form, and the least strain, are refined until the map changes by less than the linear resolution anywhere over the Faces.
- **Determinism and speed:** the result is deterministic, and Ψ is cheap enough to map the moved curves at every step of a drag.

The closed forms of the table are what the computed development and the least strain give on those Surfaces. They are tested against the general computation within its accuracy.

### 3. Several Faces are joined along their smooth Edges

**Rule: the Faces of a Surface Sketch are laid out in the flat as the one surface they form. Two Faces are joined along every Edge they share that is smooth (G1), and the flattening continues across that Edge with its first derivatives (C1). An Edge they share that is sharp joins nothing: it is a boundary of the flat on both sides.** An Edge is smooth as the kernel decides it elsewhere: by its stored flag (`Edge::is_smooth`), or otherwise by the normals along it, as Offset Surface and Thicken decide it. The Faces must be connected through smooth Edges.

So a curve drawn across a smooth Edge continues on the next Face, tangent on the Faces where it is tangent in the flat.

| Faces | Result |
|---|---|
| one Face | section 2 |
| Faces connected through smooth Edges (a plane, a fillet and a cylinder; the pieces of a split Face) | one flat |
| two Faces of the set that also share a sharp Edge | joined along the smooth Edges; the sharp Edge is a boundary on both sides |
| a Face that meets the others only at sharp Edges or at a Vertex, or that belongs to another Body | refused: `NotTangent`, naming the Face |
| planar Faces among them | as every other developable Face; a set of planar Faces alone is a valid Surface Sketch, although the UI offers Surface Sketch only on Faces that are not planar |
| a Face of the set lost upstream | `FeatureError::Reference` |
| a Face of the set split upstream | all of its pieces belong to the set: they are joined along the cut, which lies on one Surface and is smooth |

### 4. Holes and bands: where the sketch goes around

The Faces, joined along their smooth Edges, form one surface D. A way around D is a **hole** or a **band**.

**Rule: a hole was cut out of a Surface. A boundary Loop around it lies on one Surface of the Faces, and that Surface continues beyond the Loop and closes there smoothly. A band goes around by itself: no Surface of the Faces closes it. Around a hole the flat is one piece. Around a band it continues by a motion R of the plane, which the flattening finds together with Φ: going around once moves the flat by R.**

Around a band, the flat is therefore not one image of the Faces but a row of them: the **main turn** and its copies under R^k, the **turns** k = …, −1, 0, 1, …, each of them the Faces once more. A point of the plane on turn k lies on the Faces where the point R^−k(x, y) of the main turn lies. A pole where the Surface is smooth (the pole of a sphere, or of a revolved NURBS Surface) is an ordinary point of D. The apex of a cone is a corner, so a cone does not close smoothly over its apex: a Face around a cone is a band.

| Faces | Way around | Flat |
|---|---|---|
| a piece of a Surface, Faces joined without a ring, a cap of a sphere over its pole | none | one piece |
| a plate with a drilled hole; a dome with a vent, at its pole or not; a NURBS Surface with a cut-out | a hole | one piece |
| a band of a sphere between two parallels | a hole: the sphere closes on either side | one piece, strained like every Face of a sphere |
| a Face around a cylinder; a ring of Faces that unrolls into a strip (the sides and fillets of a rounded block) | a band | turns side by side, shifted by R without end |
| a Face around a cone (a frustum, or up to its apex); a ring of a torus; a NURBS tube | a band | turns about a point c (on a cone, by 2π · sin α about the image of its apex), out to half a turn on each side of the middle of the main turn; beyond lies the **cut**, a ray from c |
| any number of holes together with at most one band | as above | as above |
| two bands (a whole torus, a T of tubes), or closed with no boundary (a whole sphere) | – | `NoFlattening`: no row of copies lays it out in a plane |

**The main turn** is every Face once, laid out from the Face of the origin across the joins, and cut where the band closes: at the seam of a Face closed around its Surface, or at the Edge where laying out a ring of Faces meets itself again. The main turn and its cut are only how the flat is drawn. The mapping is the same on every turn.

**Turns about a point overlap.** Copies turned about c overlap one another after a full turn, so a point on the far side of c would lie on two turns. The flat therefore reaches half a turn to each side of the main turn, and beyond the cut a point lies on no turn (section 9). A curve that winds farther around c than that, such as a spiral around the apex of a cone, has no place in a plane; a helix on a cone is the Helix feature.

### 5. The sketch measures lengths on its Faces

**Rule: what holds a length holds the length on the Faces, and a dimension shows that length.** A length is measured along the image of the segment or the curve that a planar sketch measures. Every other relation is a condition in the flat:

- incidence: coincident, on a curve, concentric, tangent, G2, G3, midpoint;
- the directions of the flat: horizontal, vertical, parallel, perpendicular, collinear, symmetric;
- angles.

On a curved Face an angle exists only where two curves meet, and directions at different places cannot be compared; the flat gives every direction a meaning. Where the Faces are developable, an angle in the flat is the angle on the Faces at every point where the curves meet.

| Relation or dimension | The length on the Faces |
|---|---|
| length of a line, an arc or a spline | the length of its image |
| distance of two points | the length of the image of the segment between them in the flat |
| distance of a point from a line, distance of two lines | the length of the image of the segment across the line in the flat |
| distance in x or in y | the length of the image of the segment along x or y in the flat, from the one point to the line through the other |
| radius, diameter | the length of the image of the circle or the arc, divided by its angle in the flat (by half of it for the diameter) |
| Equal length, Equal radius | the lengths above, equal |

On developable Faces each of these lengths is the length in the flat, so the equations of the planar sketch hold unchanged. That is the special case, tested against the general one. On other Faces, the residual is the length integrated along the segment or the curve in the metric of the Faces.

### 6. The sketch remembers where its points lie on the Faces

**Rule: after every solve, the sketch keeps the place of every point on its Faces: the Face, the parameters on its Surface, and the turn. When the Faces change (a radius, a refitted Surface, a Face added or removed), every place is carried to the new Faces and flattened by the new Φ, and the result is the start value of the solve. Then the constraints decide; what they leave free stays where it was on the Faces.**

- A free point stays at its angle on a cylinder whose radius changes. A ring closed across one turn stays closed, because R changes with the Faces. A curve keeps the number of turns it runs around.
- A dimensioned length keeps its length on the Faces, because a dimension holds the length on them (section 5).
- While the Faces do not change, the flat coordinates of the last solve are the start values, as in every planar sketch.

**Carrying a place:** a parameter keeps its value along a direction in which its Surface is periodic or unbounded (the angle and the height of a cylinder, a cone, a sphere or a torus), and its share of the range along a bounded one (a NURBS Surface, whose parameters change with its knots and keep their share). A place on a Face that was split upstream lies on the piece that contains its parameters. A place that lies beyond the new Faces is still a start value; if its point stays beyond the Faces after the solve, its entities have no image there (section 9).

**The origin is a place like every other**, carried by the same rule, and the flat is laid out from it again.

### 7. Turns in the sketch

The sketch gets R from its feature as data, just as it gets its frame.

- **A point lies on the turn it lies over.** Its coordinates say which turn that is, and its place keeps it (section 6). A point dragged across the end of the main turn moves onto the next turn, and its place on the Faces continues across the seam.
- **A relation may name a point or an entity on another turn**: its copy under R^k, with k fixed when the relation is made (from the turn the pointer ran to). The quantities of a copy are those of the point or entity moved by R^k. R is fixed during a solve, and its derivatives are those of a motion. So a line from p to the copy of p one turn on is a ring around a cylinder. A spline whose end coincides with the copy of its start, with the end tangent equal to the copy of the start tangent, closes smoothly around the part.
- **Two curves meet where their images meet**: in the flat, that is where one curve meets the other or one of the other's copies (R^k as far as their boxes reach). This also cuts a curve where it meets its own copy.
- **Errors.** An image that lies on itself (on a cylinder, a line along the circumference that is longer than the circumference) is `OverlapsItself`. A relation to another turn when the Faces no longer form a band (a Face of the ring was lost upstream) is a lost reference.

### 8. The images are exact wherever an exact Curve exists

**Rule: the image of an entity on a Face is the Curve on its Surface over Ψ_f ∘ c. That Curve is exact wherever Ψ_f carries the entity's curve to a kind of PCurve (Line2, Circle2, Ellipse2, Sinusoid2, Nurbs2), and it is the analytic Curve (a line, a circle, an ellipse) wherever it is one. A curve fitted within the accuracy of the kernel's fits (a Nurbs2 by `Surface::fit_pcurve`) is used only where no exact one exists.** Turning a Curve on a Surface into the analytic Curve it is happens in one place in `pm-geometry`. Nothing does that in general today; the intersections do it for their own cases, and they will use the same function.

| Face | Entity in the flat | Image |
|---|---|---|
| a plane | every entity | the same entity: a line, a circle or an arc, an ellipse, a spline (Φ is a motion) |
| a cylinder | a line along the axis (along y) | a line |
| a cylinder | a line across the axis (along x) | an arc of a circle, or the circle where it closes around |
| a cylinder | a line in any other direction | a helix: the Curve on the cylinder over a line in (u, v), exact |
| a cylinder | an arc, a circle, an ellipse | the Curve on the cylinder over an ellipse in (u, v), exact |
| a cylinder | a spline | the Curve on the cylinder over a spline in (u, v), exact: its control points mapped |
| a cone | a line through the image of the apex | a line (a generator) |
| a cone | an arc about the image of the apex | an arc of a circle (a parallel) |
| a cone | every other entity | the Curve on the cone over a fitted spline in (u, v) |
| every other Face | every entity | the Curve on its Surface over a fitted spline in (u, v) |
| any Face | a fixed curve converted from a Curve on the Faces (section 10) | that Curve itself |

On a cylinder, an ellipse in space (the section of the cylinder by an oblique plane) is a sinusoid in the flat, not a line. A sketch has no sinusoid entity, but such a Curve comes into the sketch by Convert from an Edge and keeps its exact image.

### 9. What lies beyond the Faces

In the flat, the Faces are the images of their Loops under Φ on every turn. **An entity lies on the Faces where it lies inside one of these images. Beyond them, and beyond the cut, it lies on nothing and has no image.**

The sketch holds the boundary of its Faces (their Edges that are not joins, holes included) as the fixed curves of an implicit derivation, made with the sketch and never removed, as a 3D sketch holds the planes of its frame. These curves are named after the Edges. With them, the user sees where the Faces end and can put points on their Edges and Vertices, and the curves of the sketch are cut at the boundary.

| Entity | Image |
|---|---|
| inside the Faces, on any turn | the whole curve, as a chain across the Edges it crosses |
| crossing the boundary of the Faces or the cut | the pieces inside, cut there |
| outside the Faces, over a hole, or beyond the cut | none |

What takes an image as a whole (a path, a guide, Convert) refuses an entity that leaves the Faces, with `LeavesFaces` naming the entity. What takes pieces (the regions, Split Line, Extrude) takes the pieces inside.

### 10. Convert in a Surface Sketch

**A Surface Sketch converts what lies on its Faces: a Curve on one of their Surfaces is flattened through its PCurve.** That covers an Edge inside the Faces, or a Curve of another Surface Sketch or of a Projected Curve on the same Faces. Its image is the source itself (section 8). A source that does not lie on the Faces is refused (`NotOnFaces`): putting it onto them is a projection, which is the Projected Curve (later).

Offset works in the flat as in a planar sketch; on developable Faces it is the offset along the Faces. Intersection and Silhouette are refused (`PlanarOnly`) until a case needs them.

### 11. The regions of a Surface Sketch are the pieces of its Faces

**The regions of a planar sketch are the bounded pieces into which its curves cut the plane. The regions of a Surface Sketch are the pieces into which the images of its curves cut its Faces.** They are found on the Faces, not in the flat. The images of the pieces of the curves (cut by sections 7 and 9, construction geometry left out) are imprinted into a copy of the Faces as one sheet, joined along their smooth Edges (`imprint_face`). Every connected piece of that sheet is a region, so a region can span several Faces. Only on the Faces does one rule cover holes, seams, rings and poles: a band between two rings around a cylinder is a region, whereas in the flat it is an endless strip.

As in the plane, a curve that bounds no region (an end inside the Faces, or a bridge) leaves no Edge: a new Edge with the same piece on both sides is not a boundary. The piece outside every closed curve is a region too, because the Faces are bounded.

A region is named as in the plane: `Region(sketch)`, by the entities that bound it and their sides. Where an Edge of the boundary bounds it, that Edge counts through the derivation of the boundary. The view of a region carries its triangles on the Faces and in the flat.

### 12. What a Body takes from a Surface Sketch

| Use | Takes | Result |
|---|---|---|
| **Split Line** (new feature) | a Surface Sketch | its Faces in the Body, split as the sketch's regions split them (section 11); the new Edges are named after the entities they come from. Fails with `NothingSplit` if no curve splits a Face. |
| **Extrude** | regions of a Surface Sketch, a depth d > 0, Reverse, the results of every extrude | The pieces of the Faces under the regions, offset by d along the normals of the Faces (offset Surfaces of their Surfaces) and joined to the pieces by side faces along the normals: the solid Thicken builds from the pieces as a sheet, the same construction rather than a second one. Without Reverse it goes the way the Faces face, with Reverse into the material. The result is as for every extrude: Add raises the regions (emboss), Remove sinks them (deboss), and New body and Intersect are also offered. The options that need a plane (draft, a direction, ends at objects, the offset start) are not offered. Fails with the errors of Thicken (`Collapses` where d reaches a radius of curvature on the concave side) and of the Boolean. |
| sweep path, loft guide | entities | their images: chains of exact Curves where section 8 gives them; `LeavesFaces` |
| Convert into another sketch, Pierce | entities and points | their images, and S_f(Ψ_f(p)) for a point |
| Revolve, Planar Surface, Hole, every profile in a plane, Transform of the sketch | – | refused as a reference of the wrong kind: a Surface Sketch has no plane and lies on its Faces |

### 13. What the user sees and does

The user draws on curved Faces as on a plane, and never has to guess where a curve lands or how far a length is true.

#### Opening and choosing the Faces

- **Opening.** The context menu of a Face that is not planar (`FaceMesh.planar` false) offers Surface Sketch. The tab Sketch offers the same command, which asks for a Face. The sketch opens on that Face, and the point under the pointer becomes the origin.
- **Choosing the Faces.** The page of the sketch has the field **Faces**. While the field is active, a click on a Face adds or removes it. A Face that is not joined to the set by a smooth Edge is refused, and the reason is shown at the Face. The button **Add Tangent Faces** adds every Face joined to the set by smooth Edges, as Select Tangent Chain does for Edges. While the field is active, the Faces that can be added are outlined.
- **Display.** The Faces of the sketch are shown as they are; the rest of the model is faded.

#### Drawing on the Faces (wrapped)

- **The point under the pointer** is found on the mesh of the Faces. The kernel sends the flat coordinates of every point of the mesh on the main turn, and the UI interpolates within the triangle under the pointer.
- **The turn follows the way the pointer went.** The UI keeps track of the turn the pointer is on. At every move of the pointer, and at every move of the camera while a tool is active, it takes the new point on the turn nearest the previous point: of the candidates R^k(p), the one nearest the previous point in the flat. Between two events the pointer moves only a little on the Faces, so the nearest turn is the one it went on to. Running once around a cylinder (turning the view while the pointer stays on the Faces) puts the pointer one turn on, and running back takes it back. When the pointer leaves the Faces and returns elsewhere, it takes the nearest turn, the shorter way. A tool's next point and every snap use this point, so a line ends on the turn the pointer ran to.
- **Visible curves.** Curves are drawn where they are visible. What lies behind the Faces is not drawn.
- **Snapping across turns.** Points and curves snap on every turn. After running once around, snapping onto the start of a line makes its end coincide with the copy of its start one turn on (section 7): a closed ring.

#### Unwrapped

- **The turns are shown.** The main turn is drawn as the Faces are, its cut edges dashed. The turns beside it are drawn as shadows (lighter, without shading, labelled +1, −1, … at their middle), as far as the sketch reaches and one more on each side. For turns about a point, the shadows reach the cut, which is drawn as a line.
- **Every curve on every turn.** Every curve is drawn on every turn shown, all alike: the turns are the same Faces, so a curve lies on all of them. A line that runs from the main turn into the next one can be seen to come back into the main turn from its other side, where it lands on the Faces again. A curve on any turn is picked as its entity, and snapping to it on another turn relates to the copy (section 7).
- **Drawing.** Picking and drawing work on every turn.

#### Unwrap and Wrap

- **Unwrap:** every point of the main turn's mesh, of the entities and of the regions moves from its place on the Faces to its place in the flat, laid into the tangent plane at the origin (the frame of the sketch), over about half a second. The camera turns to look at the flat from the front, and the rest of the model is hidden. Then the shadow turns, and the curves on them, fade in. A curve on another turn moves from its place on the Faces to its place on that turn, so the user sees it unroll off the Faces beside the main turn.
- **Wrap:** the shadow turns fade out, then the same movement runs in reverse.

#### Knowing what the flat does

- **Status line.** The status line of the open sketch says what the flat is, e.g. "3 Faces · lengths true", or "3 Faces · lengths change by up to 2.4 % in the flat", followed by "· goes around" where there is a band.
- **Strain tint.** Unwrapped, a button tints the Faces by the strain of the flattening, from none to the largest, so that the user sees where the flat is not true.
- **Dimensions.** A dimension shows the length on the Faces, which is the length it holds (section 5).

#### What the UI computes

For every point, the kernel sends its place on the Faces and its place in the flat on the main turn, together with R. The UI only does four things: it interpolates between the two places (the animation), interpolates within a triangle (the pointer), moves curves by R^k (to draw them on every turn), and chooses the turn of the pointer. None of this decides anything about the model: R and every place come from the kernel, and the turn of the pointer is the user's input, as the pixel position of the pointer is.

### 14. Where it lives

- **pm-geometry:**
  - `Flattening` of a set of patches (a Surface over a box), with joins (a pair of PCurves of one Edge on two patches), the band and its seam, and the origin, all given as data. It provides Φ_f, Ψ_f, R and the largest strain, together with the developments and the least strain.
  - The analytic Curve of a PCurve on a Surface, in one place (section 8).
  - The length of the image of a segment or a curve, with its derivatives (section 5).
- **pm-sketch:**
  - R as data, and references to a point or an entity on another turn.
  - The cuts of curves with their copies.
  - Length relations measured through a metric that the feature hands over (the flat's own on developable Faces).
  - The places of the points.
  - The implicit derivation of the boundary (built on `FixedCurveEntity`, which exists).
- **pm-features:**
  - The placement `SketchPlacement::Faces { faces, origin }`.
  - The checks of the set of Faces (`NotTangent`), and the holes and bands (`NoFlattening`), decided from the topology and the Surfaces of the Faces and passed to the flattening as data.
  - The flattening, kept in the cache per set of Faces and Surfaces.
  - The carrying of the places.
  - The image of an entity, of a point and of a region, computed **in one place**: the placement of the sketch. Today about 20 places call `frame().to_world()` themselves; they will ask the placement instead.
  - The regions by imprint, Split Line, and the Extrude of a Surface Sketch.
- **Protocol and file:**
  - The placement `faces`, and the places of the points (in the file, so that a reopened sketch follows its Faces as before).
  - The view of a Surface Sketch adds the flat coordinates of the Faces' mesh on the main turn, R, the images with both places of every point, and the largest strain.
  - The protocol gets a new version.
- **UI:** the command and the field Faces; the wrapped and unwrapped views with their turns; the animation; the status line and the strain tint.

### Errors

| Error | When |
|---|---|
| `FeatureError::Reference` | a Face is lost |
| `NotTangent` | a Face is not joined to the others by a smooth Edge; names the Face |
| `NoFlattening` | the Faces form two bands, or close without a boundary |
| `FlatteningFolds` | the flattening folds the Faces (they are curved too strongly) |
| `FlatteningFails` | the flattening does not converge |
| `OverlapsItself`, `LeavesFaces` | per entity, naming it |
| `NotOnFaces` | Convert of a source that does not lie on the Faces |
| `NothingSplit` | Split Line: no curve splits a Face |
| the errors of Thicken and of the Boolean | Extrude of a Surface Sketch |

## Cost

- **Flattening:** closed forms O(1) per point. The computed development and the least strain are computed once per set of Faces and Surfaces and kept in the cache. Their cost depends on the method chosen when it is built; the estimate for the idea below is 0.1 to 0.3 s for one Face of double curvature.
- **Images:** exact ones O(1); fitted ones one `Surface::fit_pcurve` of Ψ_f ∘ c per entity and Face.
- **Lengths on the Faces:** free on developable Faces (the planar equations). Elsewhere, per length relation and Gauss–Newton step, a quadrature along the segment or the curve with the first and second derivatives of S and Ψ (16 to 32 points).
- **Places:** about 32 bytes per point (the Face, two parameters, the turn); carrying them costs one evaluation per point per change of the Faces.
- **Turns in the sketch:** one more kind of reference in `quantity.rs` (a quantity moved by a fixed motion). The cuts test each pair of curves against the copies their boxes reach.
- **Regions:** one imprint into a copy of the Faces per regeneration of the sketch.
- **Dragging:** after every solve, the images of the moved entities as polylines (Ψ per point): closed form on developable Faces with a closed form, Newton otherwise.
- **Code:** the consumers of the sketch's frame (about 20 places) move to the placement.

## Order of the work

1. `Flattening` in pm-geometry: the developments (closed forms, and computed ones), the least strain between them, joins, holes and bands, R, and the proof against folds. Also the analytic Curve of a PCurve on a Surface.
2. The Surface Sketch in the kernel: the placement with its Faces and origin; the checks of the set; R; places and their carrying; lengths on the Faces; references to another turn and the cuts with copies; the derivation of the boundary; the exact images as chains across Edges; the errors; protocol and file.
3. The UI, unwrapped: the command and the field Faces; the main turn and the shadow turns with every curve on them; the status line and the strain tint.
4. The UI, wrapped: the pointer on the mesh with its turn kept by continuity, and snapping across turns; the animation.
5. Paths and guides, and Convert and Pierce of the images.
6. The regions by imprint, and Split Line.
7. The Extrude of a Surface Sketch.

## Implementation ideas

These are not part of the sign-off. They are what is to be tried first, and decided while the code is written.

- **The least strain:** a bicubic B-spline map per Face of double curvature over its box, its control points as the unknowns. A developable Face is a rigid piece with three unknowns (its motion). The residuals are the components of ε at the Gauss points of each span, weighted by the square root of the element of area, and the joins and R at the Gauss points of the shared Edges. ε is quadratic in the control points, so the residuals and their derivatives are exact.
- **Solving it:** Gauss–Newton on the normal equations, which are banded within a Face and coupled along the joins. A sparse decomposition in the order of the Faces, or conjugate gradients; whichever measures better.
- **Start values:** on each Face, the map that keeps lengths along the parameter lines through a point, laid out from the Face of the origin. Whether Gauss–Newton reaches a sector from there on a band of double curvature is to be measured.
- **Refinement and folds:** a span is halved where the map changes between two refinements by more than the accuracy. Per span, det J_f is a polynomial of degree 5 in u and in v, and its Bernstein coefficients prove it positive.
- **The developments of an extrusion and of a developable NURBS Surface:** along their rulings, or as the least strain with its minimum 0.
- **Ψ:** by Newton, starting from the closed form or from a grid of the map.

## Open points

None. Mirror and pattern are later (below).

## Later

- **Mirror and pattern** (undecided, 2026-12-04): a feature regenerated in a mirror image or at an instance of a pattern puts its Surface Sketch on the images of its Faces ([pattern.md](pattern.md), section 17). The user's direction so far: a pattern probably along the u and v directions, a mirror probably about x, y and z. Still to be checked: whether the rule of section 2 (the sketch looks from the side the Faces face) already gives the mirrored flat.
- **Keys for the turn:** a key while drawing that moves the pointer one turn on or back, in addition to running around.
- **Projected Curve:** a planar sketch projected along its normal onto Faces, as a feature of its own. It is also how a source that does not lie on the Faces gets into a Surface Sketch.
- **Ends of the Extrude of a Surface Sketch** other than a depth (up to a Face, up to an offset of a Body).

## History

- 2026-12-03, first proposal: one Face; the domain of the integral was open; sketches over several Faces were left for later.
- 2026-12-03, the user's first review:
  - Sketches over several Faces joined tangentially are integral to the feature.
  - On a periodic Surface, the way the pointer runs around should decide in 3D how often a line goes around, and in 2D the user should see copies of the Faces, the main one drawn differently from the others.
  - Revised: several Faces, turns, and the UI of both views.
- 2026-12-04, the user's second review:
  - In 2D the curves on other turns are not faint.
  - A dimension shows the length on the Faces.
  - Curves are exact wherever possible: lines and circles on cylinders, the original entity on planes, splines only where nothing exact exists.
  - The method of the flattening is an implementation idea, not the plan.
  - The solve should follow the Faces when they change (e.g. a diameter), by their (u, v) rather than by turns alone.
  - An Extrude of a Surface Sketch uses offset Surfaces, connected properly.
  - No counter of turns at the pointer, and no curves drawn where the Faces hide them.
  - Holes and bands are told apart: a hole was cut out of a Surface, a band is a hole by itself.
  - Open points: the accuracy as proposed; the start values and the solver to be decided while coding; the origin to be proposed (now a place, section 6); changed images inherent; Convert of sources off the Faces unclear (now refused, the Projected Curve does it); keys for the turn later; the Projected Curve another feature.
  - Revised: sections 2, 4 to 8, 10, 12 and 13; Wrap became the Extrude of a Surface Sketch; developable Faces are always unrolled exactly.
- 2026-12-04: signed off by the user. Afterwards, mirror and pattern moved from the open points to later, with the user's direction so far.
