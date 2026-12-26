Status: approved by the maintainer session, to be confirmed by the user; built.

# Mirror and Pattern in the sketch

This document specifies two tools of the sketch that make images of what is drawn: **Mirror** makes the mirror image of entities at a line, **Pattern** repeats entities along one or two directions, along a curve, about a point, or in the 3D sketch about a line. Mirror is a tool of the planar sketch alone. It says what an image is, how it follows its source, what becomes of it when it is edited, and what cannot have one. The Mirror and the patterns of bodies and features are other features ([pattern.md](pattern.md)); the copy of a whole sketch is in [sketch-copies.md](sketch-copies.md), geometry from outside the sketch in [sketch-outside.md](sketch-outside.md), Chamfer and Conic in [sketch-chamfer-conic.md](sketch-chamfer-conic.md). How the code is documented is in [writing-docs.md](writing-docs.md).

## Decisions to confirm

The maintainer session decided the first two, the others were made while Pattern was built; the user has not confirmed them yet.

1. **Trim keeps a cut-off end that holds the carrier, and only that**, for every entity and not only for images ([below](#trimming-an-image-a-rule-of-trim)).
2. **A point left with nothing but `Symmetric` goes with its entity**, for every deletion ([below](#deleting-one-side-a-rule-of-deleting)).
3. **An edit of the extent of an instance takes its entity over** as one of the user; no construction geometry stays under it ([below](#principle-1), principle 5).
4. **A new spacing leaves the seeds where they are** and moves the end of the step, instead of moving both by half of the change ([below](#principle-1), principle 2).
5. **A step about a line of a 3D sketch is an arc across that line with a centre of its own on it** ([below](#principle-1), principle 2). The instances turn as that arc runs, not as the line does, so a line that is turned over leaves them where they are.
6. **A converted seed, centre or axis whose source is gone is reported** instead of repeating less without a word, and an edge that is a seed and is cut into pieces is repeated in all of them ([below](#cases-1), cases 28 and 29).
7. **A dissolved pattern leaves relations in every instance, and no dimensions** ([below](#dissolving-a-pattern)). A dimension is a number to change; one per instance would fill the sketch with labels that no longer change together.
8. **An instance that a variable takes away comes back with what was on it** ([below](#cases-1), case 37). The variable sets the number alone, so the sketch does not depend on the numbers it had in between, as it does not for a dimension ([variables.md](variables.md), rule 3).
9. **A pattern along a curve has no step in the sketch.** It keeps its number and its distance itself, both of which may follow an expression ([below](#principle-1), principle 2), as a distance along a curve is no line, no arc and no dimension of the sketch.
10. **A pattern whose curve is cut goes on along the piece it began on** ([below](#cases-1), case 41). Evenly spaced, its instances then lie over that piece alone, so a cut of the curve moves them.

Two more, on Chamfer and Conic, are in [sketch-chamfer-conic.md](sketch-chamfer-conic.md).

## Goal

1. **Half is drawn, the whole is there.** A user draws half a contour, picks a line, and has a closed contour that bounds a region. Moving one side moves the other.
2. **One is drawn, all are there.** A user draws one slot, hole or tooth and has the row, the grid or the ring. The spacing and the angle are dimensions like all others, with expressions; the number is changed later without drawing again, by hand or by an expression.
3. **An image is geometry like any other.** It bounds regions, is dimensioned, snapped to, dragged and used by every feature.
4. **An image is edited where it is.** Trimming or rounding one instance changes that instance and leaves the others.
5. **50 instances of 20 entities stay fluent** while the sketch is edited and dragged.

## Mirror

### Principle

**1. An entity is its points, and its image is the entity of the same kind on the images of its points.** Every entity but the fixed curve and the text is defined by its points (and a circle by its radius). So the image needs no kind, no equation and no field of its own: it is an ordinary entity, with the construction flag, the knots, the nodes, the degree and the handles of its source.

**2. The image follows by the relations that exist.** Every image point is tied to its source by `Symmetric` about the line, a mirrored circle to its source by `EqualRadius`. Nothing new stands in the file, and the user sees, removes and adds these relations like all others. Neither side is the master: dragging the image moves the source.

**3. A point has one image about one line.** The image of a point P about the line a is, in this order:

| P | Its image | Relation |
|---|---|---|
| lies on a within the linear resolution | P itself | `PointOnCurve(P, a)`, unless the sketch puts P on a already |
| has a `Symmetric` about a already | its partner there | none, it exists |
| mirrored, falls on the point Q of another or the same source within the linear resolution | Q | `Symmetric(P, Q, a)` |
| any other | a new point | `Symmetric(P, P′, a)` |

Points that sources share are therefore shared by the images, and a half contour with both ends on the line closes. For a point that only shapes curves from beside them (a control point between the ends, a handle, an apex, with or without its legs among the sources), "within the linear resolution" is the resolution a relation holds (`CONSTRAINT_RESOLUTION`): no curve ends there, so nothing has to close, and a relation that pulled the point onto the line would bend its curve. Beside a leg of 0.05 mm, a hundred thousandth of a millimetre is a curvature of 0.003 / mm, and what continues the curve there would follow. The same holds for every point of a curve that is mirrored at a leg of its own, unless another source is on the point. The second row makes mirroring a second time right: whoever adds a line to one half and mirrors only that line gets an image that hangs on the image that is there.

**4. What exists is not made again.** An entity that is its own image (a line across the axis, a circle around a point of it) is not doubled; its points only get the relations of the table. Neither is an image of the same kind that exists on the same points already, e.g. the leg of a spline, which comes with the image of its spline.

**5. No relation is added that says nothing, and none is left out because it holds now.** The middle of a circular arc follows from its other points, so it gets no `Symmetric`; a point the sketch already holds on the line gets no second `PointOnCurve`. A point and a line that both come from the model do get their relation, although the solver moves neither of them: the model moves them. A point of the model off the line has a free image, which follows only by its `Symmetric`. A point of the model on a line of the model is its own image only as long as it lies there; if a change of the model takes it off the line, its `PointOnCurve` contradicts the model and the sketch reports that, instead of keeping an image that is none.

**6. The line may lie outside.** A straight edge of the model or a line of an earlier sketch is taken in by the implicit derivation every relation uses. The sources are entities of the sketch; geometry of a derivation is allowed among them, and its image is a free entity tied to fixed points, so that it follows the model.

### Trimming an image: a rule of Trim

Trim deletes the piece the user clicks. If the end it takes off has a constraint, the point stays with it, but nothing holds the rest of the line on the straight line through that point any more. Measured: a line with both ends fixed has 0 degrees of freedom, and 1 after its end is trimmed off; a mirrored line the same. So a trimmed image would no longer be parallel to the image of its source.

**A point that a cut takes off stays only where it holds the straight line or the circle of the piece that is left, and then it stays on it** (`PointOnCurve`), as the sharp corner of a Sketch Fillet does. This is a rule for every entity, not one for images. On that carrier the point has one freedom, its place along it:

| What is on the cut-off end | What it says | The end |
|---|---|---|
| nothing | nothing | goes |
| one equation that decides the place: on a line, a circle or an edge that crosses the carrier; the length of the entity; horizontal with a point, on a slanted line | nothing of the carrier | goes with its relation |
| one equation that is met all along the carrier: the height of a horizontal line, on a line along which the entity lies | all of the carrier, nothing of the place | goes, its relation passes to the new end |
| more: on two curves, two dimensions, fixed, mirrored, the middle of another entity; the origin or a point of the model | the carrier runs through this point | stays on the carrier with its relations |
| an end of another entity | that entity needs it | stays with its relations, on the carrier only if they say something of it |
| the middle of an arc at which a tangency of the arc is formulated that has no form without a common point: with a conic that starts there, with a curve of the model it lies on | where the two touch | stays on the carrier, and the tangency with it, on every turn of a Surface Sketch and in every instance of a pattern |

The first case with a relation is the common one: a line that was snapped to another while it was drawn has one `PointOnCurve` at its end, and after the trim nothing is left of either. An end that stays only because another entity ends there is let go: there the user cuts the corner open. A spline takes no point on it, so nothing holds a trimmed spline through a cut-off point, as today. The same goes for the middle of an arc and the points of a spline that no piece has.

### Deleting one side: a rule of deleting

Deleting an entity takes those of its points that no entity and no constraint uses afterwards. A `Symmetric` is such a use, so deleting an image, or its source, would leave its points behind, each tied to a point of the other side and shown for nothing.

**A point that ends no entity any more and has no constraint but `Symmetric` goes with its entity, and the relation with it.** A point with a dimension or another relation stays, as today.

### Cases

| # | Case | Result |
|---|---|---|
| 1 | point, line, circle, arc, ellipse, arc of an ellipse, both kinds of spline, conic | image of the same kind (principles 1 and 2) |
| 2 | half a contour with both ends on the line | closed, one region if the line is construction geometry |
| 3 | the mirror line itself among the sources; a line on the axis | its own image, not doubled |
| 4 | a line, an arc, an ellipse, a spline or a conic symmetric about the axis | not doubled; its ends are related to each other |
| 5 | a circle around a point of the axis | not doubled; its centre is held on the axis |
| 6 | the same sources mirrored again about the same line | nothing is made |
| 7 | mirrored about another line | a second image, with points of its own |
| 8 | sources that share points | the images share theirs |
| 9 | a spline with handles or a control polygon, a conic with its two legs | the image has its own handles and legs, each leg once, whether the legs were selected or not |
| 10 | an entity of a derivation (Convert, Offset, the boundary of a Surface Sketch but its fixed curves) | free image tied to fixed points |
| 11 | relations and dimensions among the sources | not copied: the ties carry them over |
| 12 | a text, a fixed curve | refused with its name (`NoImage`) |
| 13 | a circle, an arc, a point or a curve seen edge-on as the line | refused with its name (`WrongEntityKind`) |
| 14 | a Surface Sketch | mirrored in the flat; the line may be named on another turn |
| 15 | a 3D sketch | refused (`PlanarOnly`): there `Symmetric` about a line is a half turn, no reflection |
| 16 | the source or the image is deleted | the other side stays, free; points and relations go by the rule of deleting |
| 17 | the line is deleted | the image stays, free |
| 18 | the source is trimmed, rounded or split afterwards | the image keeps its extent and follows the points it is tied to: the positions are linked, not the structure |
| 19 | the source turns with the model by more than a right angle, and a curve runs on from the image or stands on it | the curve goes along with the image and keeps its side ([sketch-solver.md](sketch-solver.md), 7) |

### Errors

| Error | When |
|---|---|
| `Sketch.NoImage { entity }` (new) | a source whose points alone do not define it: a text, whose glyphs a reflection would reverse, and a fixed curve |
| `Sketch.WrongEntityKind` | the mirror line is no line |
| `Sketch.Degenerate` | the mirror line is not longer than the linear resolution |
| `Sketch.PlanarOnly` | in a 3D sketch |
| `Sketch.NotOnEntity` | a point of the model on a line of the model within the linear resolution, but farther from it than the resolution a relation holds: it is neither held on the line nor off it |
| `Sketch.Overconstrained`, `Sketch.NotConverged` | of the solve, as for every edit |
| `Sketch.SourceOutside { object }` (new) | a source that is no entity of the sketch; the message says to convert it first |
| `Sketch.AlreadyMirrored { line }` (new) | every source has its image about the line already, or is its own, with its relations: nothing would be made, and the user would see neither a change nor a reason |
| `BadRequest` | no source |

The edit applies as a whole or not at all: one source without an image refuses it.

### Cost

Two unknowns and two equations per image point. For S sources with P points in a sketch of C constraints the edit takes O(P · C + S · E) for E entities, to find the partners and what exists. Every tie names the points of the line, so sources and images are one block of the analysis, whose QR costs O(m · n²): measured 0.01 s per edit for 80 image points, 0.1 s for 180, 1 s for 380 (see the measurement below). Half a contour lies far below that.

### Data

- `SketchEdit::Mirror { entities: Vec<SketchRef>, line: SketchRef }` in `pm-sketch`, module `mirror.rs`. The sources are taken in the order of their IDs, whatever the order of the selection. It creates per source its image followed by the legs of the image, then the new points, then the relations.
- `SketchOp::Mirror { entities, line }`. The translation takes the line in as every reference outside; a source outside the sketch is refused.
- File: nothing new.

### In the sketcher

**Mirror Entities** (panel Modify) is a tool. With entities selected when it is chosen, they are its sources and it asks for the line at once; otherwise a click adds or removes an entity, and Enter or the button on the page goes on to the line. Escape goes back from the line to the entities, then leaves the tool. An undo takes back the last click on an entity, before anything of the sketch. Over a line, of the sketch or outside it, the kernel previews the whole image; the click makes it. The page lists the sources and says what is asked for next. Afterwards the images are the selection and the tool is left; what only repeats the click on the line, e.g. the second of a double click, goes with the tool, so that the images stay selected. Whether a click picks entities or the line is what the clicks, keys and buttons before it left, not a setting the click carries: entities, Enter and the line may follow each other faster than the kernel answers. If an undo takes all sources away, the tool asks for entities again.

## Pattern

### The comparison

(a) **Relations.** The step is a construction line that a dimension drives; every instance is ordinary geometry, and a new constraint "the point P lies n steps from Q" ties each of its points. (b) **An object that owns its instances.** The sketch holds a pattern: its seeds, its step, its number and what is skipped. The instances are entities of the sketch that belong to it, as the entities of a derivation belong to theirs.

| Criterion | (a) relations | (b) object |
|---|---|---|
| spacing and angle as dimensions with expressions | yes: the step is real geometry | yes, by the same geometry |
| the number stays editable | no: nothing knows what belongs together; the number is only a count of leftovers | yes: a field of the object |
| skip an instance, bring it back | delete it; back only by a new pattern | an entry of a list |
| names of instances (the faces of an extrude and the holes of a Hole hang on them) | counted; an instance made again is another one | from the seed and the index; an instance that comes back is the same one |
| a change of the structure of the seed (a trimmed, rounded or added entity) | the instances keep the old shape | every instance follows |
| trim or round one instance | as every entity | a rule is needed (principle 5) |
| dragging and dimensioning an instance | yes | yes |
| a chain that runs on from instance to instance | no: a point has one tie | yes (principle 4) |
| cost of 50 instances of 20 entities | 2,000 unknowns in one block: **56 s per edit, 0.9 s per step of a drag** (measured) | the unknowns of the seed and the step: 1–3 ms per edit, 0.1–0.5 ms per step of a drag (measured) |
| file | a relation per point | an optional list and an optional field per instance object |

**Recommendation: (b), with the step of (a) as real geometry.** The number, the skipped instances and the names decide it: they need something that knows the pattern, and (a) has nothing that does. The cost points the same way. It could be lifted for (a) by a solver that eliminates points only one relation holds, but that would not give (a) the rest.

A third way, instances computed after the solve and fixed for it like converted geometry, is simpler than (b) and was dropped: an instance could then be neither dragged nor dimensioned to move the pattern.

### Principle

**1. A pattern is its seeds, its step and its number.** The instance (1, 1) is the seed itself. Every other instance (i, j) that is not skipped has, per seed, one entity of the kind of the seed on the images of its points under the motion M(i, j):

| Layout | Step | M(i, j) of a point S |
|---|---|---|
| linear, one or two directions | per direction a construction line from A to B; it spans one step, or the whole row | S + (i − 1) · u₁ + (j − 1) · u₂ with u = B − A, or (B − A) / (n − 1) over the whole row |
| circular | a construction arc around the centre C; its opening is one step, or the whole range | S turned about C by (i − 1) · φ with φ the opening, or the opening / (n − 1) |
| circular, full turn | the centre alone | S turned about C by (i − 1) · 2π / n |
| circular in a 3D sketch | a construction arc across the line L the pattern lies about, its centre C on L; its opening as in the plane. A full turn needs only the line | S turned about L by the same angles, in the sense in which the arc runs |
| along a curve C of the length L, by a distance d | none | C(sᵢ) + Rᵢ (S − C(0)) with sᵢ = (i − 1) · d the way along the curve from where the pattern begins on it, and Rᵢ the turn of the tangent from there to the instance, or none where the instances are shifted |
| along a curve, evenly | none | the same with sᵢ = (i − 1) · L / (n − 1), or (i − 1) · L / n where the curve comes back to its start |

The curve is a line, an arc or a spline of the sketch or an edge of the model, which is taken along as the line of a direction is, and the pattern begins at its start or, reversed, at its end. The seed keeps its place beside the curve: it does not have to lie on it, and what lies at the start of the curve lies on the curve in every instance. In a plane Rᵢ is the angle between the two tangents; in space it is the turn that takes the tangent along without turning about it, as the frame of a sweep with a rigid profile does. Beyond the end of an open curve the way goes on straight along the tangent there, so a number or a distance that is too large is no failure; around a closed one it goes on around. A circle, an ellipse and a conic are no such curve: a circle has no start, and about its centre the circular pattern repeats already.

**2. The step is geometry the user sees.** The tool makes the construction line or arc from a point of the seed to where that point lies in the first instance (the centre of a circle or an arc, else the first point of the first seed; for a circular pattern the first that does not lie on the centre), with the dimension of its length or its opening. A direction picked from an edge or a line holds it `Parallel`; without one it is horizontal, a second direction vertical (in a 3D sketch along x and along y). From then on they are ordinary: the spacing takes an expression, the direction another relation, and instead of the step a user may dimension the distance to the last instance. Before a solve, which moves everything as little as it can from where it is, the step is laid out anew from what it hangs on: along the direction it had from its start, or in its sense about the centre, as long or as open as its dimension says. So with a new value of the dimension, on the page, at the dimension or from an expression, the instances move and the seeds stay, as far as nothing else holds the end of the step. And where the model or an edit puts the seed somewhere else, the instances go along: an end left behind by more than a step would lie nearer on the other side of the seed, and the row would turn over to it.

The arc of a step about a line of a 3D sketch starts at the same point of the seed, and its centre is the foot of that point on the line. That it lies across the line is no relation the user sees or could delete but belongs to the step, as the plane of an arc belongs to an arc: the centre is on the line, and the ways from it to the start, the middle and the end are at a right angle to it. The three rows hold a half turn and one near the full turn as well as a small one, where a plane taken from the ends of the arc would be lost. The line is a line of the sketch or a straight edge of the model, which is taken along as reference geometry as the direction of a linear pattern is. In a drag the centre, the middle and the end of the step count next to nothing against what the user drew: they lie as far out as the seed does, and the line would turn over to spare them the way. A point is no axis there, because it gives no direction, and a line is none in the plane.

A pattern along a curve has no step, because the sketch has no dimension along a curve: the pattern holds the number and the distance, and each of the two keeps the expression it follows beside it. The curve is drawn by the user and stays theirs: the instances go along with it, and what holds an instance moves the seed and the curve.

**3. An instance follows; it costs nothing until something holds it.** An instance point that only instances use has no unknown: it is placed from the solved seed and step after every solve, and it is determined exactly if no free direction of the solution moves it. A point that something else names (a dimension or a relation on the instance, an entity of the user that ends there, a drag) enters the system with its own unknowns and the equation P = M(i, j)(S), as the copy of a point on another turn of a Surface Sketch does today. So an instance is dimensioned, dragged and built on like any geometry, and each such use costs two unknowns (in a 3D sketch three). An instance entity has no equation: a rigid motion keeps an arc an arc. An instance of a circle shares the radius unknown of its seed.

**4. The image of an image is an image.** A point of a seed may itself be an instance point: the user makes the end Q of a tooth coincident with where its start P lies in the next instance. Then the image of Q in the instance i is the image of P in the instance i + 1, and the teeth are one chain that shares its points; in a full turn the last one ends on P itself. This is the rule the turns of a Surface Sketch have (the copy of a copy is the copy of its original): motions of one pattern commute and add up. An instance point is therefore known by its original and its offset from it, which may lie one beyond the number. The motions along a curve do not add up: two steps after each other are not the step to the third instance, unless the curve is a line or an arc. A seed that ends on an instance of its own pattern is refused there (`PatternOfItself`).

**5. An edit that changes the extent of an instance makes it one of the user there.** Trim, Split, Extend, Fillet and Chamfer of an entity of an instance first put an entity of the user in its place, on the same points and with its relations (a circle with `EqualRadius` to its seed), and then work on that; the pattern notes that it makes no entity there. The entity of the user is named as a piece of the one it replaces, so that whatever refers to it finds it. It follows the pattern through the points it shares and through the rule of Trim above; the other instances stay as they are. Skipping the instance and bringing it back restores it whole. No second entity stays under it: it would lie on the first one, be picked and bound regions with it. The same edit on a seed changes the seed, and with it every instance: the pieces of a seed take its place among the seeds, and the arc of a fillet or the line of a chamfer between two seeds becomes a seed. The step is never cut: every instance would move.

**6. The names come from the seed and the index.** The pattern is named like its kind in the sketch (`Sketch 1 / Linear Pattern 1`), an instance as in [pattern.md](pattern.md) (`… / Instance 3 / Instance 1`), its entities and points `Copy(seed, instance)`. They do not depend on the number or on what is skipped. Where a seed taken from the model gets another name with its source ([sketch-outside.md](sketch-outside.md#linked-to-the-model)), its instances get theirs from it in the same step, those of an instance that is a seed itself included: so no two objects ever claim one name, and what refers to an instance finds it as it finds the seed.

### Cases

| # | Case | Result |
|---|---|---|
| 1 | the number grows | the new instances are made; the names of the old ones stay |
| 2 | the number shrinks, an instance is skipped | its entities go with the constraints on them; a point an entity of the user still ends on becomes a point of the user where it is, with a new name, as for a removed derivation |
| 3 | a skipped index beyond the number | stays stored and acts again when the number grows |
| 4 | the number 1 | no instance; the pattern stays and can grow again |
| 5 | the user deletes an entity or a point of an instance | the whole instance is skipped |
| 6 | the user deletes a seed | its instances go; with the last seed the pattern |
| 7 | the user deletes the step, the centre, the axis or the pattern | the pattern goes with its instances as in case 2; the seeds stay. The sharp corner of a fillet or a chamfer that the user made in one instance becomes a point of the user as well: the relations on it hold what was cut there |
| 8 | a drag of an instance | pulls its point; seed and step follow, as far as they are free |
| 9 | a dimension or relation on an instance, also between two of them | allowed; it moves the seed and the step (principle 3) |
| 10 | trim, split, extend, fillet, chamfer on an instance | its entity becomes one of the user (principle 5) |
| 11 | the same on a seed | every instance follows (principle 5); where something of the user hangs on the sharp corner of an instance (an end, a dimension, a relation), that corner stays there as the one of the seed does. That holds in a later pattern as well, also where it repeats an entity the user took over in that instance (10), and where the end of a step stands for the corner |
| 12 | insert a point into a spline, raise its degree, convert it, change a text, on an instance | refused, naming the seed to change |
| 13 | a text as a seed | allowed: a rigid motion keeps it a text |
| 14 | a fixed curve as a seed | refused (`NotRepeatable`): its curve would move with unknowns, and the relations on a fixed curve take it as constant |
| 15 | an entity of a derivation as a seed | allowed: the instances follow the model. A pattern is a use of what it repeats, starts at and lies about, as a relation is, so the rules of [sketch-outside.md](sketch-outside.md#linked-to-the-model) hold: cases 27 to 30 |
| 16 | a seed that is an instance of an earlier pattern | allowed; an instance of the same or a later one is refused. What an edit makes of the instance, the later pattern repeats in its place, with the relations on what it repeats: the pieces of the seed there, what joins two of them, the entity of the user (principle 5) |
| 17 | a mirror image as a seed; an instance as a source of Mirror | allowed; the second brings the points of the instance into the system |
| 18 | instances that lie on each other, on the seed or across it | allowed, each is made; the regions take curves on each other as one |
| 19 | a chain that runs on (principle 4), closed in a full turn | one closed contour that shares its points. The point of the instance at which the seed ends stays also where that instance is skipped or its entity became one of the user; where what the point repeats is deleted, it becomes a point of the user at its place. The same holds once that point is the sharp corner of a fillet or a chamfer at the end of the seed |
| 20 | a Surface Sketch | the motion acts in the flat: true on Faces that unroll; on Faces laid with strain only the first step has the length of its dimension on the Faces |
| 21 | a 3D sketch | both patterns as in the plane; the line or edge that gives a direction, or that a circular one turns about, runs any way in space. A point as the centre is refused (`PlanarOnly`), and so is a line as the axis in the plane (`SpatialOnly`) |
| 22 | a copy of the sketch (Transform Sketch) | the pattern goes with it, renamed |
| 23 | fillet or chamfer of the corner where a seed runs on into its own next instance | refused (`FollowsSeed`): the two sides of the corner are one seed at two places; between two instances it is rounded there |
| 24 | trim, split, extend of the step | refused (`StepOfPattern`) |
| 25 | the corner at which the step starts | rounded as if the step was not there |
| 26 | the value of the dimension of the step changes | the end of the step goes there and the seeds stay; where the end is held, the seeds move (principle 2) |
| 27 | the source of a seed, of the direction, of the centre or of the axis gets another name, moves, or changes its size | the pattern goes along, however far (principle 2), and the instances are named after the seed as it is called now |
| 28 | an edge that is a seed is cut into pieces that lie on one curve | the seed stays as the whole, as construction geometry, and the pieces become seeds next to it: every instance shows what the original shows. An edge the cut adds is not repeated |
| 29 | the source of a seed, of the centre or of the axis is gone | the sketch reports it (`Lost`), naming it, instead of repeating less without a word |
| 30 | a seed becomes a curve its points do not define | reported (`NotRepeatable`) |
| 31 | a curve of the user runs on from an instance or stands on it, and the seed turns, or a new number of the step takes the instance past its other end | the curve goes along with the instance and keeps its side, the seed stays where the user or the model has it ([sketch-solver.md](sketch-solver.md), 7) |
| 32 | a conic as a seed | brings its two legs, selected or not, each once: every instance shows its triangle, as the image of a mirror does. The pieces of one whose legs are seeds have their legs repeated as well, and a conic the user takes over in an instance (10) takes its legs there along. A pattern that has the conic already keeps the seeds it is given: legs left out stay out, and one stored without them stays as it is |
| 33 | the axis of a pattern is trimmed or split | the pattern stays, about the first of the pieces: they lie on one line |
| 34 | the axis is a seed or an instance of another pattern | allowed; with that pattern or its instance gone the one about it goes as well. An instance of the pattern itself or of a later one is refused (`PatternOfItself`) |
| 35 | the axis becomes a curve that is no line with its source, or loses its length | reported (`WrongEntityKind`, `Degenerate`) |
| 36 | the pattern is dissolved | every instance becomes geometry of the user where it is ([below](#dissolving-a-pattern)) |
| 37 | the number follows an expression, and a variable changes | the pattern has the new number once the sketch regenerates, as in the cases 1 and 2. Where the number grows back, what the user put on the instances beyond it, e.g. a dimension, is there again; if the sketch was edited with the smaller number, it is gone as in case 2 until that edit is undone. Opening the sketch and closing it with OK is an edit too |
| 38 | the expression gives no whole number, 0, or more instances than a pattern may have | refused with the reason, on the page as in the table of variables, which also names the sketch and the pattern |
| 39 | a plain number is typed where the number follows an expression | the pattern keeps the number and no expression |
| 40 | the curve of a pattern is dragged, or moves with the model or a dimension | the instances go along with it, the seed stays |
| 41 | the curve is trimmed, split or shortened by a corner | the pattern stays, along the piece it began on. By a distance, the instances on that piece stay where they are, and those beyond it go on straight |
| 42 | the user deletes the curve, or it goes with its source | the pattern goes as in case 7; a source that is gone is reported (`Lost`), as in case 29 |
| 43 | the curve is a seed as well, or an instance of an earlier pattern | allowed; an instance of the pattern itself or of a later one is refused (`PatternOfItself`) |
| 44 | the curve is closed, or its two ends lie in one point | evenly, the instances lie at one nth of its length each, and none on the seed |
| 45 | the curve loses its length in a drag | the instances lie on the seed until it has one again |
| 46 | the distance follows an expression, and a variable changes | as in case 37; a distance that is not above 0 is refused with the reason |
| 47 | another kind of layout is asked for a pattern there is | refused (`WrongEntityKind`): its step or its curve is what it is |
| 48 | the instances turn, and the curve turns round on so short a way that it is a cusp but for the linear resolution, or runs back on itself along a straight line | refused with the curve (`Degenerate`): behind the turn the instances could stand either way. Shifted, the pattern is made |
| 49 | a curve is trimmed, split or extended at an instance that follows from it: one of its own instances along it or about it, one of a seed along a curve, or an instance of its instance | the end lies there and is a point of its own, not on the instance: a pattern would else follow from itself. Where the instances move with the length of the curve, the end is not held on them either; a curve of the user that cuts at the same place holds it. An end of a seed on an instance of its own row or ring stays on it (principle 4) |

### Dissolving a pattern

Dissolving makes every instance geometry of the user where it is. Its entities and points keep their names, and so everything on them stays: dimensions and relations, entities that end there, a feature that takes a region or a curve of an instance, a later pattern that repeats one. It is one step of the history, and an undo brings the pattern back as it was.

What held an instance in its form was its seed. In its place each instance gets the relations of the seeds among each other, between what repeats them there:

| Between the seeds | In an instance |
|---|---|
| a relation that names no axis of the sketch (parallel, tangent, equal, a point on a curve, …) | the same |
| horizontal or vertical, along z in a 3D sketch, where the instance has that axis along one of the sketch | along that one: the same in a row and after a half turn, horizontal for vertical after a quarter turn |
| the same where the instance lies askew: lines | parallel to the first line along that axis, and the first ones of two axes perpendicular to each other, so that a rectangle stays one |
| the same: two points | nothing, as no line says the direction |
| the fraction at which a point lies on a curve, a ratio, the fullness of a conic | the same, with its expression |
| the distance of two lines, which makes them parallel | parallel |
| any other dimension; a fixed point | nothing (decision 7): each instance has a size and a place of its own from here on |

A relation the instance has already is not made again. The rest goes as follows:

- The step goes with its dimension and its direction, as where the pattern is removed: it said where the instances lie, and nothing asks for that any more. A step that another pattern repeats, lies about or goes along stays, as construction geometry of the user.
- A skipped instance leaves nothing. An entity the user took over is one of the user already and stays as it is, with the relation that gives a circle the radius of its seed.
- A chain that runs on (principle 4) shares its points as before, so a closed contour stays closed.

### Errors

| Error | When |
|---|---|
| `Sketch.NotRepeatable { entity }` (new) | a fixed curve as a seed |
| `Sketch.SourceOutside { object }` | a seed that is no entity of the sketch |
| `Sketch.InstanceCount { count, limit }` (new) | a number of 0, or more than `MAX_PATTERN_INSTANCES` = 1,000 in all |
| `Sketch.SkipSeed` (new) | the instance (1, 1) is to be skipped |
| `Sketch.PatternOfItself { entity }` (new) | a seed, a step, a centre, an axis or a curve is an instance of the pattern itself or of a later one; a seed that ends on an instance of its own along a curve |
| `Sketch.FollowsSeed { object }` (new) | cases 12 and 23, and merging two points that are both held |
| `Sketch.StepOfPattern { step }` (new) | case 24 |
| `Sketch.OutOfRange` | a spacing or an angle outside the range of its dimension; a distance along a curve that is not above 0 |
| `Sketch.Degenerate` | every point of the seeds lies on the centre or the axis of a circular pattern with a step; an axis or a curve without a length |
| `Sketch.WrongEntityKind` | a direction or an axis that is no line, a curve that is no line, arc or spline, a pattern asked for that is none, a step kept about another centre or axis |
| `Sketch.PlanarOnly` | a point as the centre in a 3D sketch |
| `Sketch.SpatialOnly { line }` | a line as the axis in the plane |

### Cost

For I instances of a seed with E entities and P points, of which U points are used by something else:

- **Solve and analysis:** the unknowns of the seed and the step and 2 · U more, instead of 2 · P · I. For 50 instances of 20 entities that is the first row of the measurement below, not the last.
- **Placing** the others: O(I · P), a handful of products each. What is used is found once per solve in O(entities + constraints).
- **Bringing the instances up to date** after an edit: O(I · (E + P)) lookups by name.
- **Memory:** per instance point and entity what every point and entity takes, and 16 bytes for its original and its index.
- **File:** about 200 bytes per object, as for geometry drawn by hand; its names are checked in O(n log n). The instances are stored, not rebuilt: objects of the user made later lie between them in the order the solver works in, and a sketch opened from a file solves as the original.

### Data

- `SketchPattern { name, seeds, layout, expressions, skipped, taken }` with `PatternLayout::Linear { first, second }` (the second is optional; each `LinearDirection { step, spacing, count }`) and `PatternLayout::Circular { axis, count, turn }` (`PatternAxis::Center` a point of the plane, `PatternAxis::Line` a line of a 3D sketch; no turn is the full turn, else `AngularDirection { step, spacing }`), `Spacing::{Step, Whole}`, and `PatternLayout::Along(CurveDirection { path, count, spacing, reverse, turned })` with `CurveSpacing::{Even, Distance}`; `expressions` holds what the numbers of the layout follow (`PatternExpressions { first, second, distance }`, [variables.md](variables.md)); `taken` holds what the user took over (principle 5). Invariant: seeds, steps and the centre, the axis or the curve exist and are no instances of this or a later pattern.
- `SketchPoint::instance` and `Entity::instance`: the pattern, the original and the steps to it. At most one of derivation, copy on a turn and instance is set.
- The end of a step from instance to instance is the image of its start and no point of its own; a step over the whole row or range has an end of its own.
- `Equation::InInstance`: a row per coordinate (two, in a 3D sketch three), P − M(S), with the derivatives by S and by the points of the step, for the points something else holds. The others have no unknown: `Sketch::place_images` places them after the solve, and `Freedom::changes` in `pm-numerics` tells whether a free direction moves them.
- `Sketch::lay_out_steps`, before every solve that follows an edit, new values or a change of the derivations: puts the steps where principle 2 says.
- `InstanceMotion` (`pattern/motion.rs`) is the only place that knows M(i, j) and its derivatives. A turn about a centre in the plane is the turn about the line through it along z.
- `Along` (`pattern/along.rs`): the motion along a curve and its derivatives by the points of the curve. The curve and its length are found once for all instances (`PlacedPaths`). For a held instance the derivatives take in how the curve changes with its points and how the length up to the instance and the turn of the frame change with it; for a spline through points that is `InterpolationChange` in `pm-geometry`, and one with nodes of its own has them follow its points within the solve.
- `Builder::step_across` in `system.rs`: the rows that hold the step about a line across it.
- `Sketch::lay_out_followers`, before every solve that follows an edit, new values or a change of the derivations: puts the images that a change left behind where they go, and the middles of the arcs that end there halfway, in turn with the steps, as a step may start at an instance and a pattern may turn about one or go along one. An image with unknowns of its own that began where it was would hold back what it repeats and what its motion follows from, and so would the middle of an arc.
- `Sketch::settle_patterns`, after every batch, when the sketch is opened and when its derivations change: makes, updates and removes the instances. Within a batch the objects of an instance that goes stay, so that a later operation may still name them.
- Edits: `AddPattern` (seeds; per direction where along, the value, the number and the spacing; the skipped instances; it makes the pattern, then per step the construction line or arc, its new points, its direction and its dimension), `SetPattern` (all of it anew; a step is kept or new), `RemovePattern`, `DissolvePattern` (it makes the relations of the instances). Module `pattern.rs` with `pattern/make.rs` for the edits, `pattern/dissolve.rs` for [dissolving](#dissolving-a-pattern), `pattern/motion.rs` for M(i, j), `pattern/settle.rs`, `pattern/rule.rs` for principle 5, `pattern/numbers.rs` for numbers that follow expressions and `pattern/restore.rs` for the file.
- Protocol: the four operations, the expressions of the numbers beside the layout, `SketchView::patterns` (with the place of the marker of every instance, skipped ones included) and `instance` in the views of points and entities.
- File: `patterns` in the sketch and `instance` on points and entities, all optional. A file without them reads as before, an older kernel refuses a file with them as an unknown field, and the version of the format stays 1. A pattern about a line is a layout of its own there (`circularAboutLine`, as in the protocol), which leaves the one about a centre as it was; an older kernel refuses it as an unknown kind. The same holds for one along a curve (`alongCurve`). `expressions` of a pattern is written only where a number follows one, and an older kernel refuses it as an unknown field.

### In the sketcher

**Linear Sketch Pattern**, **Circular Sketch Pattern** and **Sketch Pattern along a Curve** (panel Modify, on their buttons Linear pattern, Circular pattern and Pattern along a curve) are tools with a page of their own. The page begins with the selected entities, a linear one along one horizontal direction, a circular one over the full turn about the origin of the sketch, in a 3D sketch about a line that is still to pick, one along a curve evenly over a curve that is still to pick, and holds: the entities; per direction the line or straight edge it runs along, reversible, the distance to the next instance or from the first to the last, and the number; a second direction to switch on; or the centre (a point, or a circle or an arc for its centre), in a 3D sketch the axis (a line or a straight edge), the full turn or an angle to the next instance or from the first to the last, and the number; or the curve, from its end if so chosen, evenly over it or by a distance, turned with it or as the original, and the number. The other way of spacing keeps the instances where they are. A click in the view picks what the active box of the page takes; a line or a curve it takes is also picked where an axis of the origin is drawn on it, as for the line of a mirror.

The kernel previews the page at every change, wherever the pointer is, and the page says why it refuses one. Every instance has a marker in the view: a click on it skips the instance, or brings it back. OK or Enter makes the pattern in one step; Cancel, Escape or another tool drops it. Enter and Escape do so also while a number is typed on the page, Enter only once every number has a value. Every number takes an expression, which the kernel evaluates; the number of instances and the distance along a curve keep one that names a variable of the part, and shows its value with the mark Σ then. What it repeats is selected again after that, so that a tool chosen instead begins with it. An undo first takes back the clicks on the view whose picks and skipped instances the page holds, one by one, and leaves what was typed on the page since; then it goes on with the steps of the sketch, and the page drops what it no longer finds.

A double click on an instance or on the step, or the edit button on the page of a selection that belongs to a pattern (a seed, an instance, the step), opens the same page for it; the page of the selection also dissolves the pattern, and removes it with its instances. A pattern does not become one of another kind there. A step that exists stays until another direction, centre or axis is picked: its size on the page is the number of its dimension, and where that follows an expression or was removed the page says that it is changed in the sketch. An instance is coloured as every entity by whether it is determined.

## Measured on what is built

On 2026-12-23 and 2026-12-24, optimized test build on a machine whose 16 threads were busy with other jobs (the range over several runs): 50 instances of a closed contour of 20 lines, and 1,000 instances of a circle.

| Sketch | Unknowns | One edit | One step of a drag | Regions |
|---|---|---|---|---|
| 50 × 20 lines, nothing on the instances | 44 | 0.7–2.7 ms | 0.1–0.5 ms | 4–10 ms |
| 50 × 20 lines, one point of every instance held | 142 | 1.5–8.5 ms | 0.3–0.7 ms | |
| 50 × 20 lines, the length of one line of every instance dimensioned | 238 | 17–28 ms | 0.5–1.5 ms; at an end of a dimensioned line 4–9 ms | 3 ms |
| 1,000 circles | few | 0.9–2.5 ms | 0.2–0.6 ms | 3–11 ms; drawn by hand 3–6 ms |

What a step of a drag costs depends on what is dragged. A point that no dimension holds, in the seed, in an instance or at the end of the step, takes one or two steps of the solver. An end of a line that is dimensioned in every instance pulls against all 49 dimensions, and the solver takes the line around with it in more steps: 4 ms for a step of the pointer of 0.04 mm, 8–9 ms for one of 0.36 mm.

Making the 50 instances takes 1.6–6.5 ms, the 1,000 circles 1.8–5.6 ms. Through the session, with the regions and the answer to the UI, the 50 instances of 20 lines take 32–52 ms to make (the first ones of a process up to 120 ms), 14–32 ms to edit and 17–64 ms to open from a file; the most a pattern may have of them, 1,000 instances with 20,000 lines, 1.4–1.5 s to make, 0.6–0.8 s to edit and 0.8–0.9 s to open. With a dimension on every instance 16–18 ms of the edit are the analysis, almost all of it its QR: seed, step and all held points are one block of 247 equations. It grows with the third power of what is held, as for every large block (open point 1).

Where the direct solve fails or takes an entity to nothing, the solution is followed ([sketch-solver.md](sketch-solver.md)). Instances are left out of the question what vanishes, as each has the size of its seed, and one that nothing holds has no unknowns there either; the look at a solution that is found costs at most 0.01 ms with 50 instances. Two dimensions that contradict each other are refused after 5 to 25 ms with 50 instances without anything on them, and after 0.24 s with 20 instances and a dimension on every one, of which following takes 0.19 s: each held instance has a motion of its own there.

## Measurement

On 2026-12-23, optimized build, one closed contour of 20 lines and its images, every image point tied by `Symmetric` about one line: two equations per point that name the seed, the image and two shared points, as the relation of way (a) would.

| Instances | Points | Solve | Analysis, once per edit | One step of a drag |
|---|---|---|---|---|
| 1 | 23 | 0.14 ms | 0.05 ms | 0.02 ms |
| 5 | 103 | 0.7 ms | 9.5 ms | 1.9 ms |
| 10 | 203 | 2.3 ms | 106 ms | 17 ms |
| 20 | 403 | 10 ms | 0.96 s | 78 ms |
| 30 | 603 | 23 ms | 6.8 s | 0.2 s |
| 50 | 1,003 | 42 ms | 56 s | 0.92 s |
| 50, not tied | 1,003 | 0.2 ms | 1.1 ms | 0.15 ms |

The analysis decomposes a sketch into blocks, and the ties make one block of all instances. The way the pattern is built, principle 3, has the unknowns of the first row.

Also measured: an arc and its image have as many degrees of freedom as the arc alone, with and without a tie of its middle, and after a drag the middles are mirror images to 10⁻¹⁵ mm either way.

## Open points

1. **Large mirrors.** From about 200 image points on an edit takes longer than 0.1 s. Points that only one relation holds could be eliminated before the analysis; this would help Mirror, the turns of a Surface Sketch and every sketch with many ties. It belongs into `pm-numerics`.
2. **The corner where a chain runs on** (case 23), rounded in every instance: the two trimmed ends of the seed would be tied over the step.
3. **A face as a seed.** The outline of a face that was converted is repeated line by line, so an edge the face gets later is not in the instances (case 28), and a contour that needs it is open there.
4. **The legs of a spline.** The handles and the control polygon of a spline are repeated only where they are selected with it, unlike the legs of a conic (case 32) and unlike in a mirror. To bring them, every edit of the points of a spline has to give its new legs to the patterns, as the cut into pieces does.
5. **A circle, an ellipse and a conic as the curve of a pattern.** A conic and an arc of an ellipse have a start and could be gone along; how the curve changes with their points is written for no other use yet. A closed one would need a point that says where the pattern begins.
