# Objects outside the sketch

This document says what an open sketch takes from the objects before it (vertices, edges and faces of the model, curves and points of earlier sketches; in an edit in context also the vertices, edges and faces of the other components, by the same rules, see [assemblies.md](assemblies.md#editing-a-part-in-context)), how that stays when the model changes, and what the relation Pierce does for curves that pierce its plane. Which solution the sketch takes when it is solved again is in [sketch-solver.md](sketch-solver.md). The splines of the sketch are in [sketch-spline.md](sketch-spline.md), the sketch on Faces that are not planar in [surface-sketch.md](surface-sketch.md).

## Images in the plane

### Goal

A point of the sketch lies where a curve outside the sketch starts or ends, e.g. the center of a polygon at the start of the spline along which it is swept.

### Principle

**An object outside the sketch counts as what it becomes in the sketch.** Whoever names it in a relation, a dimension or while drawing names its image in the plane; the kernel takes the image into the sketch as construction geometry through an implicit derivation `Convert`. A point always becomes a point. That is why the points of a curve are there independently of the kind of curve: a spline for which a sketch has no image still gives it its ends and fit points.

| Object outside | Image | Relations |
|---|---|---|
| vertex, point of an earlier sketch (end, center, fit point, origin) | point | like a point of the sketch that does not move |
| Edge or Curve on a line with distinct projected ends | line | like a line |
| Curve whose projection is one point | point entity with the name of the projected Curve, retaining the two endpoint references of an open Curve | both point on Curve and midpoint hold all coordinates at the projected point |
| on a circle | circle, arc, ellipse or segment, depending on position | like a circle or arc, an ellipse or a line, as the image is one |
| on an ellipse | ellipse or segment | point on curve |
| B-spline (an edge) | a point or a line where its image lies within the tolerance of one (a curve seen edge-on, as a conic), else a fixed curve of its image, or one per arc where its image folds (below) | like a point or a line, or, of the fixed curve, point on curve, a point in its middle (where it halves its length), tangency of a line, an arc or the end of a spline and a right angle with a line or the end of a spline at a point held on it (see [space-curves.md](space-curves.md), principles 12 to 14); their points count according to the first row |
| intersection curve (a curve on a surface) | that of the B-spline fitted to it in space (the row above); none (`ProjectionUnsupported`) where the fit fails | like that image; their points count according to the first row |
| text | none (`ProjectionUnsupported`) | none on the projection; its points count according to the first row |
| face | its edges | none, derivable only as a whole |

**The kernel says what an object becomes.** The kind of the source does not tell it: a circle is a circle, an ellipse or a segment by how it lies to the plane. The answer to the question for the points to snap to therefore also says, per curve outside, what its image is: a line with its direction, a circle or an arc with its centre, an ellipse or a fixed curve (`CurveImageView`). The directions a line can leave the curve in, the relations a selection offers and what can be picked as a line or a path go by that image, and by the source only where the kernel has said nothing yet: from a circle or an arc a line runs along its tangent or its radius, from a circle seen edge-on along or across it, as from any line, and from one seen as an ellipse no direction is offered, as an ellipse takes none. A tangency of a line with a circle seen edge-on would put the line on the segment.

**The ends of a segment a curve covers are points.** A curve seen edge-on, a circle, an ellipse or an arc of one, or a planar B-spline, has outermost points in the image that no vertex marks, e.g. the top and the bottom of a circle seen from its side. They are the points the derivation yields as the ends of the segment, offered to snap to (`Outermost`, after the place where the curve pierces the plane, see [Pierce](#the-relation-pierce)) and named by the curve and the end (`PointOf` with `start` or `end`), like its centre. A pointer finds them where a circle or an ellipse has them, off the plane; for a B-spline, whose places over them are not computed, at the image itself.

A pointer finds the midpoint of a projected line at the midpoint of its source line, even with the sketch plane tilted in the view. When a curved source projects to a segment, its midpoint belongs to the segment between projected extrema. Offer it at that location in the sketch plane. Halfway around a circle seen edge-on can project onto the rim, where drawing should snap to the Curve itself.

The points of the shown earlier sketches can be selected, including those of construction geometry, just as in every feature that takes a point of a sketch; for this they appear as points in the view.

If an end lies in the plane of the sketch (the plane is perpendicular to the curve at the end), its image is the place where the curve pierces the plane; a test checks this against the derivation `Intersection`. If it lies beside it, it is the projection.

### What the pointer finds

**What the view shows is what a click takes, and what a click takes is what the relation then names.** The rule holds for every view of the plane: straight, from the side and from behind.

- **An object is found where it is seen, and stands for its image.** The pointer finds a vertex, an edge or the middle of an edge where the model has it. The position it gives is the image in the plane of the sketch, along the normal of the plane and not along the line of sight, as the kernel makes it: a point put on an edge lies on the image of the place clicked, a line started on a vertex starts at its image. Where object and image are seen apart, a dashed line joins them. A guide crosses a curve on its image.
- **Only what is seen is found.** An edge or a vertex that a face hides, an object of a hidden body and what the section cuts away are no targets, neither themselves nor the points the kernel offers on them (`Viewer.curveDepth`); a crossing, a quadrant or a foot on an edge counts where the edge is seen at the place whose image the point is, the centre of a circle where any of the circle is seen. In a wireframe, which draws no faces, nothing hides anything.
- **Of several objects at the same place of the screen the one in front is found.** Looking down on a block, the bottom edges lie exactly behind the top edges; the sketch is linked to the top ones.
- **The nearest object is meant.** Points come before curves, and curves before faces. Of several points the nearest to the pointer is taken, whatever it is; only of those that lie within `SAME_AIM_PX` of the nearest, which a hand cannot aim apart, the kind decides: a point of the sketch, the middle of a line, a point of the model, a point the kernel offers. The same holds for a curve of the sketch and one of the model, so that a converted edge is found as the curve of the sketch. And it holds for a curve and its leg, e.g. of a conic or of a spline by control points, which touch where the curve ends: there the curve is found.
- **The hovered object is the one taken.** With a tool that places something, the view emphasizes what the position snaps to, or the line it runs parallel, perpendicular or tangent to; the status line shows the position taken. Selecting and picking emphasize what lies under the pointer.
- **In a 3D sketch** an object of the model is its own image. A position that follows an axis through the last point keeps the axis alone where the curve under the pointer lies in front of it or behind it, and both where the axis meets the curve there.

### What the user does with a link

- **What cannot move is not dragged.** An object of the model, what the sketch took from it and the origin are selected by pressing them, but the drag moves nothing and leaves no step in the history. A selection of such objects alone offers no relation, as it holds or not whatever the solver does.
- **A drag and what it is dropped on are one step.** The end of a drag takes the operations that letting go means (`EndDrag { ops }`), so that one undo takes both back. If the kernel refuses them, the drag stays, the point where it was let go, and the message says why there is no relation.
- **A relation is there once.** What a drop on a target means and what a selection offers leave out a relation of the same kind on the same objects that the sketch has already, also where it names an object of the model that the sketch took in before. So a point slides along its edge any number of times with one relation, and removing it frees the point.
- **A badge stands where its relation holds:** at every point the relation names; for one that names curves alone, at the end two of them share where it says how they meet there (tangent, perpendicular, collinear, G2, G3), else in the middle of each curve. What cannot move bears no badge beside what can. Badges make way for dimensions and for each other. Each badge selects its relation, and Delete removes it.
- **A link can be broken.** The list of the derivations on the page of the sketch breaks the link of one (`HoldDerivation`): what it made stays where it is, with every relation on it, and follows nothing from then on. The boundary of the Faces of a Surface Sketch cannot be broken off, as the sketch lies on it.
- **What lies beside the plane says so.** Convert projects along the normal of the sketch, so a converted Edge can look as if it met a line of the sketch and lie beside it in space. The list of the derivations on the page of the sketch gives the nearest and the farthest distance of what a conversion takes from the plane, over the range of the Edge and not of its whole Curve, for the selected image, for a selected curve that runs through a point of it (a line that starts there) and for a selected constraint on either. It is information and no warning: most conversions come from elsewhere on purpose. The kernel measures it once per derivation while the sketch is open (`State::beside_plane`) and it is in the view only, never in the part.
- **A selection offers what the kernel can take.** What an object outside becomes in the sketch decides (`outsideKind`, which goes by the image the kernel names): e.g. a point joins the centre of a circular edge, but a full circle has no middle unless it is seen edge-on, and a 3D sketch takes it as a fixed curve, without a centre.

### Images that fold

**Status:** signed off (2026-12-06), built.

#### Goal

A face or an edge whose curves turn back in the image converts into the curves the sketch sees, each once, and the conversion does not fail because of how the edge is parametrized. Where two tubes of a sweep meet, the edge between them is symmetric about the plane through their middle and crosses it along the normal of a sketch in that plane: its image runs out to one point and comes back along the same arc. So does the ring where a pipe leaves a column, which runs out and back over the part of the column the pipe covers.

#### Principle

**The image of an edge is the set of points it covers, and Convert gives every part of that set once, as a regular curve.** The image folds where its regularity cannot be proven, where the tangent of the edge lies along the normal of the sketch (`Nurbs::image_folds`, the proof of the regularity of a curve with its rounding taken into account). The edge is cut at its folds; between two folds the image is a regular arc. An arc that another arc of the same edge covers is not taken again. Every remaining arc is a fixed curve of its own, fitted in its own parameter, the arc length of the image, so that the parametrization of the edge, which stands still at a fold, plays no part. A point, a segment and a curve without a fold are the cases of this rule with no fold, a straight arc and one arc, and give what they give above.

| Image of the edge | Convert gives |
|---|---|
| within the tolerance of a point | the point |
| within the tolerance of a line | one segment, from the smallest to the largest place the edge reaches along the line |
| without a fold | one fixed curve of the exact image; without points where the edge is a ring, whose curve runs on over its start; with its vertex as the point at both ends where the edge starts and ends at one vertex, at which it may have a corner |
| folds, the arcs between them cover one another | one fixed curve of the arc |
| folds, an arc covers no other (a cusp) | one fixed curve per arc, the arcs meeting at the point of the fold, ranked along the edge |
| the fit of an arc fails | none (`ProjectionUnsupported`) |

**Which arcs stay.** An arc A covers an arc B if B lies on A, its ends included: at places along B the distance of B from A times the sine of the angle at which the two faces of the edge cross there is at most the sum of the tolerances of the two parts, which are one edge. The sine is there because the faces fix an edge only across each of them, within the tolerance of the edge: where two faces meet at a shallow angle, the place of their edge along them is known to the tolerance over that sine, and the two halves of such an edge can lie further apart than its tolerance (the tubes of the report meet at about 0.6°, and their halves lie 9 · 10⁻⁵ apart, nine times the tolerance, within 10⁻⁶ of each face). An edge that is not an edge between two faces has the sine 1. An arc goes where another covers it and it does not cover that one in turn (a part of an arc: the stretch cut off by the start of a ring), or where both cover one another and the other comes first along the edge, so that the choice between the halves of a symmetric edge does not depend on rounding.

**Intersection curves.** An edge that is a curve on a surface (an intersection curve of two surfaces that has no B-spline) has no hull its image could be decided from. It is fitted by a B-spline in space, within the accuracy of the fits, and has the image of that one, whether that is a point, a segment, one arc or several.

**Points.** The ends of the arcs that stay are the points of the vertices at the ends of the edge, which exist whether their arc stays or not, for the edges that end there; the folds are points keyed `Corner` by the edge and ranked along it; an edge without vertices (a ring) has `Start` and `End` only where an arc that stays begins or ends at its start. The entities carry the key of the edge, ranked along it where several stay.

#### Cost

The folds are found with the proof of the regularity of the pieces of the range, halving down to `REGULARITY_MAX_DEPTH` halvings where it stays unproven; a fit per arc by the arc length (accuracy a tenth of the linear resolution), with a quadrature of the length per span and a root of it per place of the fit; per pair of arcs a projection at `COVER_PLACES` places and at the two ends. A face pays one fit more per arc.

### The cut of a face with the plane

**Status:** signed off (2026-12-06), built.

#### Goal

A face that the plane of the sketch passes through, e.g. the side of a tube cut by the middle plane of the tube, shows its outline in the sketch where it meets the plane. Convert of a face gave the projections of its edges only; for the tube they are its ends and its seams, not the outline the user sees in the plane.

#### Principle

**A face stands for its edges and for its cut with the plane of the sketch.** The cut of a face is the set of points of the face that lie in the plane. Convert (and Offset, which moves what Convert yields) takes both in a sketch in a plane: the projection of every edge as above, and the curves of the cut, each as the entity of its curve, only within the face (the cut ends where the loops of the face end). The curves of the cut are what the derivation yields, keyed `Section` by the face, ranked by their place where a face has several, their end points keyed `Start` and `End` the same way, so that the sketch follows the model as it does for every derivation. A 3D sketch (Convert is the identity there) and a Surface Sketch (a face stands for its edges laid flat) have no plane to cut.

| Face | Plane | Cut |
|---|---|---|
| plane | parallel to it, or lying in it | none (a face lying in the plane is its edges) |
| plane | crossing | the segment of the line of the crossing that lies in the face |
| cylinder, cone, sphere, torus | any position | the curves of the intersection of the surface and the plane within the face: lines, circles, arcs and ellipses where the section is one, else fixed curves of their fit, as for an edge |
| other surface | any position | fixed curves of the fit of the branches of the intersection within the face |
| any | the plane reaches the face only in an edge, or not at all | none: an edge in the plane is its own answer |
| any | the intersection of the surfaces cannot be decided inside the face | none, and the derivation fails with `SectionFailed` |

**Always.** A face gives its cut whenever the plane cuts it through its interior, whether or not edges of the face lie in the plane; one rule with no case for the edges. Where the face is seen edge-on, the image of its edges and its cut lie on one another, as the top and the bottom edge of a prism do in a view along it.

#### Cost

One intersection of the surface of the face with the plane over the range of the face, split at the places where an edge of the face pierces the plane (one intersection of an edge with the plane per edge of the face), a classification per branch, a fit per branch that is no conic. A face the plane does not reach costs a box.

### The side of an offset

**Status:** built (2026-12-24), to be signed off.

#### Goal

The outline of one or several faces moved outward stays outward, whatever a feature before the sketch does to the model, and however the edges are called or ordered then.

#### Principle

**An offset by a positive distance moves away from what was taken.** The curves an offset takes form chains. A closed chain moves away from the area it encloses. An open one, as the outlines of two faces with an edge in common are (the two outlines without that edge, and the edge), moves away from the first of the faces and regions taken that lies on one side of it. A negative distance moves either the other way.

On which side an area lies follows from the model: from the direction into the face or the region in the middle of each of its curves, seen along the normal of the sketch. What is seen of a strip of the width 1 of the area along the chain is counted, positive on the left and negative on the right; the sign of the sum is the side. The sum is no side where no more than the linear resolution would be seen of the whole width of the area, or where what is seen on the left and on the right cancel each other: the corners of a face are solved for, so a face that is meant to be seen edge-on is tilted by their rounding over its width.

| The chain | Its side for a positive distance |
|---|---|
| closed, also of one circle | outward; the areas do not count |
| open, of edges of one of the faces taken | away from that face |
| the edge two of the faces taken share | away from the face taken first |
| of edges of three or more faces | the chain ends where three edges meet, so each of its pieces has the same faces beside it: the rows above |
| of edges of a face that is seen edge-on | that face has no side; away from the next one taken, or as the last row |
| an edge the same face lies on both sides of (a seam, a slit) | the two sides cancel each other: away from the next one taken, or as the last row |
| the line between two pieces of a face that a feature before the sketch split | away from the piece that comes first in the model |
| an edge taken with its face and once more on its own | away from the face: an edge on its own bounds nothing |
| of edges a face lies on different sides of, as they are seen (the rim of a cylinder seen at a slant) | the side with more of the face along it |
| the cut of a face with the plane, open | as the last row: the face lies on both sides of its cut |
| of regions of an earlier sketch | as faces: away from the first region |
| of edges and curves taken on their own | to the left of the direction of its first curve, in the order in which they were taken |

In a Surface Sketch the same holds in its flat, where every Face lies on the left of its lanes.

#### Files from before

The side of an open chain used to be the left of its first curve in every case, in the order of the names of the edges, and turned over with it. A derivation says which of the two rules it follows and keeps it for good, also when its distance is changed: `awayFromAreas` in the file is the rule above, and an offset without it, which is every one from before, has the last row for every open chain. So no part changes when it is opened. The field is additive: an older kernel refuses a file that has it, as every field it does not know, so the version of the format stays.

#### Cost

A normal per lane of the faces taken, and per curve of an open chain a projection of its middle and its length.

### What the user takes over from an offset

**Status:** built (2026-12-26), to be signed off.

#### Goal

The curves of an offset can be trimmed, extended, split, rounded and reshaped like curves of the user, without breaking the link of the whole offset first, and what was not changed goes on following the model. The same holds for an offset of curves of the sketch itself, which follows these ([sketch-offset.md](sketch-offset.md)).

#### Principle

**An offset follows until it is edited, curve by curve.** Its curves lie where the sources and the distance put them; what gives one of them another extent or another shape contradicts that, so the edit makes that curve one of the user. An instance of a pattern behaves the same way ([sketch-mirror-pattern.md](sketch-mirror-pattern.md)). The distance of the rest stays editable.

| What is done to a curve of an offset | What happens |
|---|---|
| Trim, Split, Extend, Sketch Fillet and Sketch Chamfer at a corner | the curve, at a corner both, is the user's and is cut or extended as theirs |
| Insert spline point, Raise degree on the parallel of a freeform curve | it is a spline by control points of the user, then the edit |
| Convert spline on it | it is a spline by control points of the user, and no more than that |
| dragging it | nothing moves, as before: it follows. An offset of curves of the sketch itself takes these along ([sketch-offset.md](sketch-offset.md)) |
| a relation, a dimension, a pattern of it | it follows on; these do not change its extent |
| the distance of the offset, or the model, changes | the curves that follow move; those of the user stay, and none comes back in their place |
| deleting it | deletes the offset, as before; a curve that is the user's is deleted alone |
| any of this on a curve of Convert, Intersection or Silhouette | refused (`Derived`): it is the image of an object of the model |

**The curve stays in the chain.** It keeps the points it shares with its neighbours in the offset, and those go on following: the chain stays closed, and the curve goes along with that end. Extend moves the end of a line or an arc, so it gets an end of its own there. A point no curve of the offset ends at any more is the user's.

**A freeform parallel becomes a spline that can be shaped.** The parallel is held exact to a tenth of the linear resolution, which takes many control points; nobody shapes a curve with a hundred of them. So its place is taken by a cubic over even knots that deviates by a ten-thousandth of its length, at most 0.01 mm. Half of the deviation is for the fit, half for the condition below.

| Curve, distance | Control points of the exact parallel | within 0.00002 mm | 0.0001 mm | 0.001 mm | 0.005 mm | 0.01 mm |
|---|---|---|---|---|---|---|
| spline through 4 points, 36 mm long, 1.11 mm | 165 | 85 | 51 | 19 | 19 | 16 |
| the same, −1.11 mm | 165 | 83 | 72 | 32 | 21 | 18 |
| spline through 3 points, 60 mm long, 1.8 mm | 97 | 39 | 29 | 19 | 15 | 13 |
| the same, −1.8 mm | 97 | 45 | 33 | 21 | 15 | 11 |

**It passes exactly through every point of the sketch that lies on the parallel** (`SplineData::through`: the smallest change of the control points that puts it there). A line snapped onto the parallel ends on it by a relation that no spline takes; the relation goes, and without this rule the line would end up to 0.01 mm beside the curve: Trim would not find it, and an area it closed would be open. Where so many points lie on the parallel that the control points do not suffice, the deviation is lowered until they do.

| Rule considered | Why not |
|---|---|
| the whole offset becomes the user's at the first edit | the other curves would stop following, though nobody touched them |
| the edit is refused and the message says to break the link | two steps for one intention, and the link of the whole offset is lost |
| the edit is kept as a step on top of the offset and repeated after every change | a pick has no place on a curve of another shape; what comes out would be a guess |
| the exact parallel is kept as the spline | a hundred control points and more |

#### What the offset remembers

The offset still yields the curve whenever it is made again, and leaves it out: the derivation keeps the name it had and where it lay (`Derivation::released`). It is found among what is yielded now by the same rules as the curves of the sketch, and together with them ([Linked to the model](#linked-to-the-model)); where its source was cut into pieces, all of them were taken over. The file has it as `released`, an additive field: a file without it has everything the offset yields, and the version of the format stays.

#### Cost

72 bytes and a name per curve taken over. Taking a line, an arc or a circle over costs a pass over the entities and relations, a freeform parallel a rebuild of about ten fits (130 to 540 ms for the curves above at 0.005 mm in the test build).

### Pierce points

The place where a curve pierces the plane anywhere along its length is given by the derivation `Intersection` (command Intersection Points) for every kind of curve: it puts one fixed point per piercing into the sketch, which then becomes coincident like any point. In one step, for one point, the relation Pierce does it.

## Linked to the model

**Status:** built (2026-12-23), to be signed off.

### Goal

What a sketch has taken from the model stays linked to it: curves that meet at a vertex of the model meet in the sketch, and a relation, a dimension or a line of the user on an edge holds as long as that edge is there, whatever a feature before the sketch does to it or to its name. Before, an object was found by its exact name only, so a line drawn across the sketch of a block lost every relation on the block's edges, and a vertex taken alone and with an edge gave two points at one place.

### Principle

**1. An object is taken once.** Whatever asks for it (a vertex alone, an edge that ends at it, the face around it, a relation, a Convert), a sketch has one point of a vertex and one entity of an edge. A derivation that yields what the sketch has already, from the same object in the same role at the same place, shares it instead of adding it again. What several derivations yield goes when the last of them goes, and is construction geometry only if it is so for all of them.

| Case | Rule |
|---|---|
| a vertex and an edge through it, in either order | one point |
| an edge named by a relation and converted later | one entity, which bounds regions from then on |
| two faces that share an edge | one entity of the edge |
| an Offset | geometry of its own, it shares nothing |
| a held derivation (the copy of a sketch whose source did not come along) | shares nothing: its objects stay while those of the others move |
| the boundary of the Faces of a Surface Sketch | a Convert of one of its Edges takes the very objects of the boundary |
| a file written before, with two points for one vertex | keeps its two points, at the same place, with every relation on them; what is taken from then on shares the first |

**2. An object goes on as long as what it was taken from exists**, whatever that is called now. What a derivation yields now is assigned to what the sketch has of it, by the first of these rules that fits, each object at most once:

1. from the same source in the same role,
2. from the same source under the name it has now,
3. from a piece of the source, from what the source is a piece of, or from both,
4. from one of several alike of which the names do not tell which it is, where the places in the sketch do.

**The fourth rule asks the places of the sketch what the names could not tell from the places in space.** A slot across a column leaves edges of one name on both sides of it, and which of them a reference means is told by how far they moved, normalized to their extent; a column that moves far at once and leaves one of the sides is unclear by that. A Surface Sketch goes along with its Faces, so on the mantle the edge that is left lies where it lay. The measure is the one of the names (at most a quarter of their extent away, and at least twice as near as the next). Where the places do not tell either, the object is lost and the user is told: a visible error is better than a silent swap. A source of a derivation of its own (Convert of that edge) is a reference of the feature and is told as unclear there.

Where a rule leaves a choice, the places decide: the assignment with the least sum of the squares of the distances between where the objects lay and where they lie now. Moving all of them together changes nothing about it, however far they go, and equal distances are taken in their order. Something uses an object where a relation, an entity of the user, a copy on another turn or a pattern does ([sketch-mirror-pattern.md](sketch-mirror-pattern.md#cases), cases 27 to 30). The object keeps its ID, and with it everything on it, and takes the name its source has now; the names a part stores are brought up to date with every successful regeneration, so that several changes one after another are followed as well. That includes a name that stays but tells its object from others of the same name by where they lay: it takes the places of now. A file keeps every name with the places it tells its object by, also beside an equal name with other places.

| What happens to the source | What the object does |
|---|---|
| it has another name | goes on |
| it is cut into pieces that lie on one line, circle or curve | goes on as the whole from the first piece to the last, as construction geometry, if something uses it; the pieces are there next to it |
| it is a piece of an edge already, and a further cut parts it | the same: by what lies around them both new pieces are the old one, and it goes on as the whole of them; it is that piece again when the cut is taken back |
| on Faces: it is cut into pieces together with a Face of the sketch, of which the sketch keeps one part | goes on in the pieces that lie on the Faces the sketch has |
| it is cut into pieces that lie on no common curve | goes on in the nearest; lost where a relation needs the whole (a midpoint, an equal length, the angle of an arc, a share of a curve) |
| it becomes part of something larger | goes on in it; if two became one, the second lies on it as construction geometry, if something uses it |
| it becomes another kind of curve (a circle seen from the side) | takes the kind; a relation the new kind cannot take fails and names it |
| its corner is cut off or rounded | the edge goes on between other points, and a point of the user at its end goes on at the end it has now; where the sketch has a point of that end already, both lie there from then on |
| it is a vertex that was taken for itself, and is gone | lost (`Lost`), if something uses it |
| it is gone | lost, if something uses it; else removed |

**3. Of the pierce points of one curve every one goes on at its own place.** Their ranks count them along the curve and only tell their names apart. If the curve crosses the plane once more, or once less, each finds itself again by rule 2. Where a curve that crossed twice only touches the plane, both points lie at the place of the touch, and part again with it.

**4. What is offered is accepted.** The points and dimensions the kernel offers for an object outside (`snapPoints`, `dimensionCandidates`) and those it accepts for it (`pointOf` and the relations) come from one place: the image of the object in the sketch. The object is named as a whole and stands for the first curve its derivation yields; its centre and its middle are those of that image. A circle seen obliquely has its centre, and so has one seen edge on.

### What it costs

A derivation keeps per object the list of those that yield it (8 bytes and one ID, usually one). Bringing a derivation up to date is a search by name per object; relations of names are asked only for those not found so, and an assignment only where one source yields several (cubic in their number, a handful). A whole is made only for a source of which something is used and which is in pieces.

### Not included

- Implicit derivations stay when the relation that took them is deleted, as construction geometry.
- Of a source with several images (a curve that folds) only the first is offered for its centre and its middle.

## The relation Pierce

### Goal

A point of the sketch and a curve outside, selected together, offer a relation that puts the point onto the piercing of the curve through the plane, e.g. the center of a profile onto the path of its sweep.

### Principle

**A curve outside has two images in the plane of the sketch: its projection and its pierce points.** Point on curve, tangent etc. mean the projection, Pierce means a pierce point. Pierce is not an equation: the point becomes one with the point of an implicit derivation `Intersection` of this curve, just as coincident with a vertex makes it one with the point of an implicit `Convert`. The sketch follows the model via the derivation, a contradiction with other relations is reported as for any fixed point, and the relation holds the same for every kind of curve, because `plane_crossings` holds for every one.

Which pierce point is meant is decided by one rule: **the place that is now nearest to the point of the sketch** (`Vec2::nearest_of`). Pierce points that coincide within the tolerance are one place, of which the first along the curve is taken; two different places whose distances differ only within the tolerance are equally near, and neither the noise nor the order decides. The tolerance is the sum of the tolerances of two places, twice the linear resolution. The derivation contains all pierce points, the relation hangs on the name of the selected one (`Pierce(curve)`, several by their order along the curve). Every further point on the same curve takes the same derivation.

### Cases

| Case | Places | Result |
|---|---|---|
| curve crosses the plane once, inside or at an end | 1 | the point lies on it |
| curve crosses several times (circle, spline) | n | the nearest |
| two places equally far from the point, within the tolerance | n | `PierceTied`: move the point closer |
| curve only touches the plane | as `plane_crossings` reports it | like a piercing |
| curve does not meet the plane, lies in it or parallel to it | 0 | `NotPierced`; if it lies in the plane, point on curve is meant |
| search fails | – | `PierceFailed` |
| after a change of the model a different set of pierce points | – | every point goes on at its own place ([Linked to the model](#linked-to-the-model), principle 3) |
| selection: origin, point outside, several points, several curves | – | not offered |
| selection: text, face | – | not offered (several curves) |
| selection: curve of the sketch itself | – | not offered; it lies in the plane |

### Where it is built and what it costs

- **Protocol** (version 36): the reference `SketchRef::Pierce { curve, near }` next to `PointOf`; `near` is a point of the sketch as it lies before the batch, or (version 116) a place in the sketch, as that of a point to snap to. It is resolved in `sketch_edits` like a name outside, with `Intersection` instead of `Convert`. The UI cannot name the pierce point itself: it does not know their number.
- **UI:** the kind `pierce` in `constraints.ts`; it creates `mergePoints`. It is offered next to "Point on curve", also for lines, circles and edges.
- **Kernel:** no new constraint, no equation, no change to the solver or the file. Per curve one derivation with one source (about 60 bytes and n points) and on every regeneration one `plane_crossings`: O(1) for line, circle and ellipse, the general path for NURBS and intersection curves.

## Open points

- **Snapping while drawing:** Pierce points are snapped to (`SnapKind::Pierce`), one `plane_crossings` per curve of the view, computed once per open sketch with the other points of the curves. A snap to one becomes the point of the derivation, named by its place (`PierceNear::Place`), so that what is drawn from it starts on the curve in space.
- **The piercing comes before what only the image has.** A circle whose centre lies beside the plane is pierced beside the top it is seen with: 1 mm beside the plane, a circle of radius 29 has the two 0.017 mm apart, less than a pixel. A curve drawn from the top would miss the circle, and no edge, no cut and no boundary made of both would close. Where the hand cannot aim the two apart, the piercing is therefore meant (the order in `snap.ts`); zoomed in, each is found at its place.

## History

- 12-23: A sketch in a plane beside the model, seen from the side, took a click on an edge along the line of sight, so that the point landed elsewhere on the image; the points the kernel offers were taken from hidden edges and hidden bodies, in the order of the kernel, so that in a view from above a middle was linked to the bottom of a block. The section "What the pointer finds" is the rule since.
- 11-24: Bug report 2026-11-24-192942. The kernel already took the points of earlier sketches as reference geometry, the view of the sketch did not offer them (`SKETCH_PICKABLE` without `sketchPoint`, `viewObjects` without points). The selection of the report, point and spline, is covered by the relation Pierce; draft signed off the same day.
