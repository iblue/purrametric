# Linear Pattern and Circular Pattern

This document specifies how Linear Pattern and Circular Pattern create copies: which instances there are, where they lie, from which references direction and axis come, what the copies are called and where a pattern fails. How the code is documented is in [writing-docs.md](writing-docs.md).

## Goal

A part can multiply bodies, features and reference geometry along one or two directions (Linear Pattern) or about an axis (Circular Pattern): direction or axis with Reverse, spacing or angle or Up to reference, number of instances including the seed, a second direction, Instances to Skip, Instances to Vary, Vary sketch, Geometry pattern and Propagate visual properties.

What a copy under a motion needs is already in place: mirror copies bodies (`World::copy_body`), moves them (`World::transform_body`) and names them after their originals (`Copy`). Pattern uses the same function; for this it is extended by the instance, not duplicated.

## Principle

### 1. A pattern is a set of rigid motions

A pattern determines a set of instances. Each instance has an index (i, j), starting at 1, and a rigid motion M(i, j). The instance (1, 1) is the seed: M(1, 1) is the identity, it is not copied. Every other instance is a copy of the seed under its motion. What a copy is depends on what is patterned (section 5); where it lies depends only on M.

| Pattern | Instances | Motion M(i, j) |
|---|---|---|
| linear, one direction | (i, 1), i = 1 … n₁ | translation by (i − 1) · s₁ · d₁ |
| linear, two directions | all (i, j), i = 1 … n₁, j = 1 … n₂ | translation by (i − 1) · s₁ · d₁ + (j − 1) · s₂ · d₂ |
| linear, two directions, Pattern seed only | (i, 1) and (1, j) | as above |
| circular, one direction | (i, 1), i = 1 … n₁ | rotation about the axis by (i − 1) · Δ₁ |
| circular, two directions | (i, 1) and (1, j) | (i, 1) as above; (1, j) rotation by −(j − 1) · Δ₂ |

d₁, d₂ are unit vectors (section 2), s₁, s₂ the spacings, Δ₁, Δ₂ the angles between neighboring instances (section 3). The second direction of the circular pattern is not a grid but a second arm in the opposite direction; the linear pattern is a grid, except with Pattern seed only.

The number n counts the seed. n = 1 in one direction is allowed and creates nothing in this direction.

### 2. Direction and axis from a reference

An element gives either a **line** (point and direction) or only a **normal** (direction). The linear pattern takes the direction of either, the circular pattern needs a line. That is one rule for all references:

| Reference | gives | Linear | Circular |
|---|---|---|---|
| base axis X, Y, Z | line through the origin | ✅ | ✅ |
| straight edge, line of a sketch | line of the curve | ✅ | ✅ |
| circular edge, circle or arc of a sketch | axis of the circle (center, normal of its plane) | ✅ | ✅ |
| face on cylinder, cone, torus | axis of the surface of revolution | ✅ | ✅ |
| planar face, construction plane | normal | ✅ | ❌ `NoAxisLine` |
| everything else (free form, ellipse, sphere) | nothing | ❌ `NoDirection` | ❌ `NoAxisLine` |

A base plane cannot be selected as a direction: its normal is a base axis (Top Z, Front −Y, Right X). As long as there is no reference axis, the base axes serve for the most frequent choice (pattern about the Z axis). The direction of a line is the direction of the curve with increasing parameter, that of a surface of revolution that of its axis, that of a planar face the normal out of the material: the same quantities that `Shape` in `pm-analysis` delivers for measuring. **Reverse** reverses d or the sense of rotation. The sense of rotation is right-handed about the direction of the axis.

Two directions of a linear pattern must not be parallel (`DirectionsParallel`, by the rule for directions: |d₁ × d₂| · size ≤ tol with the size of the seed). Antiparallel is parallel.

### 3. Spacings and angles

| Pattern | Mode | Input | Spacing between neighbors |
|---|---|---|---|
| Linear | Spacing and instances | s > 0, n ≥ 1 | s |
| Circular | Instance spacing | Δ > 0, n ≥ 1 | Δ |
| Circular | Equal spacing | total angle θ ∈ (0, 2π], n ≥ 1 | θ / n for a full turn, otherwise θ / (n − 1) |

**Equal spacing** distributes the n instances evenly over the arc [0, θ], the last at the end of the arc. For a full turn the end of the arc is its start, the seed; the arc is closed, and the n instances divide it into n equal parts. Both are the same rule: n points evenly on an arc, where on a closed arc start and end are one point. A full turn is θ within the angular resolution of 2π; θ then becomes exactly 2π, as for the revolve. Equal spacing with n = 1 gives no copy, independently of θ.

### 4. Instances that are nothing

- **Instances to Skip:** a list of indices (i, j). A skipped instance is not created. An index outside the set of instances is ignored and stays stored, so that it acts again when the number grows. The seed (1, 1) cannot be skipped (`SkipSeed`).
- **Coinciding instances:** two instances coincide if their motions bring every corner of the box of the seed to the same point within the linear resolution. That is one rule for both patterns: for the circular pattern e.g. instance spacing 90° with n = 5 or two arms that meet after half a turn, for the linear pattern a spacing below the linear resolution. Skipped instances do not count here; the markers remain.
- Every other error of a seed feature fails (section 8).

### 5. What is patterned

A pattern has one kind of seed. Where an instance lies depends only on M (section 1); what it is, on the kind of the seed:

| Seed | Instance | Section |
|---|---|---|
| bodies (solids and sheets) | copy of each body under M; the copies of all instances are the tools of the operation of the seed (below) | built |
| features | the seed features regenerated anew at the moved place | 8 |
| features with Geometry pattern | the tools of the seed features copied, moved and applied with the operation of the seed | 9 |
| reference geometry (construction planes) | a new construction plane through the image of the plane | 14 |
| faces | Faces to Pattern | 16 |

**Operation of the copies of bodies.** The copies of a seed of bodies are tools like those of an extrude: a seed of bodies has a `ToolOperation`, and after all instances are copied, `ToolOperation::apply` applies it once to all copies, by the same rules and with the same errors as for the extrude (`NoContact`, `NothingRemoved`, `NoOverlap`). New Body is the default: each copy a body of its own. Add, Remove and Intersect with a scope go beyond that (Onshape: result body operation of Part Pattern and Mirror). Merge solids of the mirror is Add with the bodies of the seed as scope; the error of its own `ImageApart` is dropped, an image that touches no body of the scope is `NoContact`. A tool stays separate if the body in which it lies after the union has no face of a body of the scope (recognized by the names these faces carried before the union); which tool it is, its marker says. The name of the body does not decide: if a tool takes in a body of the scope, the result may carry the name of the tool. The operation belongs to the seed of bodies: features act through their own operations, planes have none. Section 4 (instances without effect) applies to seed features in an instance, not to the operation of the copies of bodies, which fails as a whole like the tools of an extrude.

**Add with sheets** (bug report 2026-11-26-234543, "Extend function to sheet bodies please", built on 2026-11-27). For sheets the counterpart of the union is knitting: if all bodies of the seed and of the scope are sheets, Add knits the sheets of the scope and the copies along the boundary edges they share ([`knit`](../kernel/crates/operations/src/knit.rs), the same operation as the feature Knit), instead of uniting them. Remove and Intersect stay with solids.

| Bodies of the seed and the scope | Copies | Result |
|---|---|---|
| all solids | | the union as before |
| all sheets | connect with the scope via shared boundary edges | one sheet in the body of the first scope body, which keeps its name |
| all sheets | a copy shares no boundary edge with the others | `NoContact`, like a tool that touches no body of the scope |
| all sheets | two faces cross, touch or lie on each other, edges with more than two faces, not orientable | the error of knitting, as for the feature Knit |
| mixed | | `NotSolid` as before |


### 6. Names

The instance (i, j) of the feature P is called `P / Instance i / Instance j` (two nested numbered names with the new token `Instance`). The copy of a body or a face with the name x is called in instance I `P · Copy(x, I)`: the same rule as for mirror (`P · Copy(x)`), extended by the instance as a second source. Edges and vertices as for mirror: a prescribed name is taken over as `Copy`, an implicit one is formed at the end of the feature from the new names of the faces.

The name of an instance depends only on its index, not on n or on skipped instances: whoever increases n₁ from 4 to 6 keeps the references to the faces of instances 2 to 4. The features are called `Linear Pattern n` and `Circular Pattern n` (two new feature tokens; the reserved `Pattern` stays unused).

### 7. Failure

| Error | When |
|---|---|
| `Reference` | direction, axis or a body does not resolve |
| `NoDirection` | the reference gives no direction (linear), table in section 2 |
| `NoAxisLine` | the reference gives no line (circular), table in section 2 |
| `TooFewBodies` | no body selected |
| `LengthNotPositive`, `AngleNotPositive` | s ≤ 0, Δ ≤ 0 or θ ≤ 0, also not a finite number |
| `AngleAboveFullTurn` | θ > 2π (equal spacing) |
| `InstanceCountZero` | n < 1 |
| `DirectionsParallel` | two directions of a linear pattern parallel |
| `SkipSeed` | the seed is in Instances to Skip |

A pattern that creates no copy after skipping is not an error: it leaves the part as it is, like n = 1.

### 8. Features as seed

**Rule:** an instance is the same sequence of seed features, regenerated in a state in which the seed features are at the place M. What happens to an input of a seed feature in the process follows from its origin, not from the feature:

1. **A sketch that a seed feature uses is moved.** The instance sees it with the frame M ∘ F instead of F. Everything that follows from it moves with it: profile, path, sections, guides and points from the sketch, the normal of the sketch as the direction of an extrude and as the axis of a hole, a line of the sketch as the axis of a revolve. That is the one place at which a feature carries its sketch into space (the frame of the `SketchEntry`); no feature gets code of its own for this.
2. **An object that an earlier seed feature created is replaced by the same object of the instance.** The reference to x becomes in instance I the reference to `P · Copy(x, I)` (section 6). This way a fillet is patterned with the extrude whose edges it rounds.
3. **Everything else stays where it is and is solved anew for each instance:** the end at a vertex, a face, a plane or a body, Up to next, Through all, the scope, an edge of the model as axis or guide, the face on which a sketch lies.

The instances are regenerated in the order of their indices, in each instance the seed features in their order in the tree. Each instance acts on the state after the previous instance, with the operation of the seed (Add, Remove, Intersect, New Body).

A seed feature in which nothing moves according to rules 1 and 2 would do the same in every instance: `NotPatternable`. Sketch and plane change no body; they are not seeds but inputs (a sketch moves with the feature that uses it; a plane is reference geometry, section 14).

| Feature | moved (rule 1) | replaced if created by a seed feature (rule 2), otherwise solved anew (rule 3) |
|---|---|---|
| Extrude | profile, direction (normal of the sketch) | end Up to vertex, Up to face/plane, Up to body; scope. Up to next, Through all solved anew |
| Revolve | profile; axis as a line of the sketch | axis as an edge of the model; scope |
| Sweep | profile, path | scope |
| Loft | sections, guides from sketches, start and connections (points of the sections) | guides as edges of the model; scope |
| Hole | points, axis (normal of the sketch) | start at the part (where the axis enters), Through all; scope |
| Planar Surface | boundary from sketch | boundary from edges of the model |
| Fillet, Chamfer | – | edges and faces of the sets |
| Delete Face, Offset Surface, Thicken, Extend Surface, Trim Surface, Knit, Move Face | – | faces, edges, sheets and tool |
| Draft | – | the faces and a neutral face; a base plane or a construction plane outside the seed stays where it is and is solved anew, and with it the pull ([draft.md](draft.md)) |
| Boolean, Delete Body, Mirror, Linear Pattern, Circular Pattern | – | bodies, plane or direction and axis |

The last four rows can be patterned only together with the feature that creates their objects (otherwise `NotPatternable`): a fillet with its extrude, a Boolean with the features that create its bodies. A pattern as a seed gives a pattern of patterns.

**Failure:** if a seed feature fails in an instance for a reason other than lack of effect (section 4), the pattern fails with the error of the feature, the feature and the index of the instance (`FeatureError::Instance`, code `Instance.<code of the feature>`; for the mirror `Image.<…>` without index). Whether two instances coincide is decided by the rule from section 4 with the box of the objects the seed features created.

**Names:** an object that a seed feature creates in instance I is called `P · Copy(x, I)`, where x is the name it carries in the seed: the same rule as for bodies (section 6). So a fillet on the edge of an instance references `Copy(…, I)`, and the name survives when n grows.

### 9. Geometry pattern

Option for features as seed. The tools that the seed features build (Extrude, Revolve, Sweep, Loft, Hole: one body per profile or point) are built once in the seed, copied and moved per instance (`copies::image`) and applied with operation and scope of the seed; the ends are not solved anew. All tools of an operation go into one Boolean per body, as for the hole. A seed feature without a tool (Fillet, Chamfer, surface features) has nothing to copy with Geometry pattern: `NotPatternable`. The scope is that of the seed.

### 10. Instances to Skip in the UI

For a pattern the kernel delivers for each instance except the seed its index and a marker: the image of the center of the box of the seed under M(i, j), the same point that the check for coinciding instances uses. Skipped instances have their marker too, so that one can bring them back. Like the connectors of the loft this is a query on the feature (`PatternFeature::markers`), not part of the result. The viewer draws the markers as long as the page is open; a click switches the instance on or off in Instances to Skip. The page shows the list with the indices (i, j).

### 11. Up to reference (Linear Pattern)

Instead of Spacing and instances, a reference determines where the last instance lies, for each of the two directions.

- **Reference:** a vertex or point of a sketch (point q), a planar face or construction plane (plane through q with normal m).
- **Length:** L = distance from the seed point p to the reference along d. Point: L = (q − p) · d. Plane: L = ((q − p) · m) / (d · m); d parallel to the plane (|d · m| · extent of a plane ≤ linear resolution) is `ReferenceParallel`. The last instance lies at L − o (Reverse offset: L + o); o ≥ 0, otherwise `DistanceNegative`.
- **Seed point:** the center of the box of the seed (the same point as for markers and coinciding instances) or a selected vertex or point of a sketch (Selected reference). One rule for all kinds of seeds (bodies, features, planes) instead of three centroids.
- **Spacing given:** n = ⌊(L − o) / s⌋ + 1, an instance exactly at L − o (within the linear resolution) counts; more instances than a counter holds: `TooManyInstances`. **Number given:** s = (L − o) / (n − 1).
- L − o ≤ linear resolution (reference behind or at the seed) is `ReferenceBehind`.

UI: per direction the choice "spacing and number" / "up to reference"; the reference is awaited until it is selected (like an end Up to vertex for the extrude).

### 12. Instances to Vary

- **Spacing increment** δ per direction (built): the spacing between instance k and k + 1 is s + (k − 1) · δ, so instance i lies at (i − 1) · s + δ · (i − 1)(i − 2) / 2 (one function `position` for both patterns); for the circular pattern the same with angles. Only where the spacing is given: Spacing and instances or Instance spacing, otherwise `IncrementNotApplicable`. Every spacing must stay above 0 (the first s, the last s + (n − 2) · δ), otherwise `LengthNotPositive` or `AngleNotPositive`. This is only a different motion M and therefore also applies to bodies and planes.
- **Dimension increments** (built for parameters of the seed features): a list of a parameter of a seed feature (`FeatureParameter`: length, angle, radius …, the same identifier as for the dimension markers and for the drivers of a feature; each feature reads and sets its number via `Feature::number` and `Feature::with_number`. `FeatureParameter` covers every number of a feature, with its kind, and every one of them can follow an expression of the variables of the part: [variables.md](variables.md)) and the increments δ₁, δ₂. Value in instance (i, j): v + (i − 1) · δ₁ + (j − 1) · δ₂. A value the feature does not accept (e.g. length ≤ 0) fails as `FeatureError::Instance` with the error of the feature. A feature that is not a seed feature is `VariedNotSeed`; a number it does not have like this, `NoSuchParameter`. Which numbers a seed feature has, with value and unit, the kernel delivers with the preview (`Feature::parameters`). Likewise a dimension of a sketch that the seed features use (`VariedNumber::Dimension`, the dimension via the name of its constraint; a count is no `VariedNumber`, and a varied number keeps the kind of its seed number, [variables.md](variables.md)): the instance solves the sketch anew with the new value (`Sketch::edit` with `SetValue`; geometry derived from the model stays as it was derived), forms the regions anew and then moves it. An error in solving fails as `FeatureError::Instance` with the sketch.
- **Modified instances** (built): per index (i, j) overridden values of the numbers (only features as seed) and a position of its own per direction or arm (distance or angle from the seed, for every kind of seed); an overridden value replaces the one from the increments, a position of its own the one from spacing and increment (one place: `Vary::place`, also for Vary sketch).

### 13. Direction from a dimension, Vary sketch

- **Dimension as direction** (built, `AxisChoice::Dimension`, the dimension via the name of its constraint): where the dimension lies in the solved sketch (`Sketch::measure`), carried into space with the frame of the sketch. A linear dimension gives the line from its first point to the second (for horizontal and vertical along the axis of the sketch, with the sign of b − a; for a distance from a line b is the foot point); Reverse reverses it. An angle dimension gives the line perpendicular to the plane of the sketch through the vertex; radius, diameter and arc angle the axis of the circle, like a circle in section 2. This adds rows to the table from section 2, the rule stays. A pattern depends on the sketches of its dimensions (`Feature::named`).
- **Vary sketch** (built, only Linear Pattern, features as seed, direction a dimension of a sketch that the seed features use): instead of moving the sketch of the dimension along this direction, instance i solves it anew with the value v + position of the instance (section 12, `position`); the motion along this direction drops out for the copy. What hangs on fixed geometry or geometry derived from the model in the sketch adapts. Without a dimension as direction: `VarySketchWithoutDimension`. Without Vary sketch the dimension is only a direction.
- **UI:** the kernel delivers the dimensions of the sketches of the seed features with the preview (the same list as for Instances to Vary); the page offers them next to the axes of the world.

### 14. Reference Geometry

Construction planes as seed (a kind of its own): instance I is a new construction plane `P · Copy(plane, I)` through the image of the plane, its frame according to the rule of every plane (`ChosenPlane::free` from origin and normal of the image, right-handed also after a reflection). Sketches on the plane are not patterned along. Several planes in one pattern are allowed. The box of the seed for coinciding instances and markers is that of the unit squares around the origins (origin ± x ± y), so that rotated planes with the same origin stay different. Axes are added as soon as there is a reference axis.

### 15. Propagate visual properties

Option for all kinds of seeds, for pattern and mirror. A pattern or mirror with the option records itself in the state (`State::propagates`).

- **Looks:** a face `P · Copy(x, I)` without a look of its own and without a look of its feature P gets the look that x has by the same order: the look of the face x itself, otherwise that of the feature that created x, otherwise the one x takes over from its own original. The rule sits in the resolution of the looks (`Appearance::resolve`), not in the features. The order is then: own look, look of the feature, inherited look, look of the part.
- **Cosmetic threads:** a thread records how its feature named the faces (`Creator`), not only its name. A hole that is regenerated anew as a seed feature leaves the thread of its copy with the option, none without the option. A thread on a copied body is copied along with the option: the same creator, extended by the copy (`Creator::copied`, it names the faces the way the copy of the faces names them), the axes moved.

### 16. Faces to Pattern

Faces as seed: a set of faces that, together with the face in which they sit, bound a boss or a pocket. An operation for this is missing (closing a set of faces with the surface of the host face into a tool). This gets a document of its own before it is built.

### 17. Mirror with the same seeds

Mirror is a pattern with exactly one instance whose motion is the reflection in the plane. Everything from sections 5, 8, 9, 15 and 16 applies to mirror unchanged, with M = reflection and the instance without index (names `Mirror n · Copy(x)` as today). Merge solids is the operation of the copies of bodies (section 5): Add with the bodies of the seed as scope.

**A reflection reverses the orientation.** A frame of a sketch is right-handed; the image of a frame under a reflection R is not. Rule: the mirrored sketch gets the right-handed frame (R x, R y, −R z). Its geometry in the plane thus stays the same (a point o + u x + v y goes to R o + u R x + v R y), only the normal points to −R z instead of R z. Therefore the instance reverses every specification a feature makes relative to the normal of the sketch or as a sense of rotation. What is specified relative to a face (whose normal the reflection takes along) or as a magnitude stays:

| Feature | reversed under a reflection |
|---|---|
| Extrude | `flip` (direction relative to the normal of the sketch) |
| Revolve | `flip` (sense of rotation) |
| Sweep | sign of `twist` |
| Hole | `flip` (side of the normal on which drilling happens) |
| Loft, Planar Surface | nothing |
| Fillet, Chamfer, Delete Face, Offset Surface, Thicken, Extend Surface, Trim Surface, Knit, Move Face, Boolean | nothing: their specifications refer to faces and edges or are magnitudes (the distance of Move Face along the normal of each face) |
| Draft | nothing: a neutral face takes its side of the material along, a construction plane that is a seed gets the reflected normal (section 14); where the plane stays and the reflection reverses the pull (a mirror at the neutral plane), the instance is drafted along the pull of the seed and is not the image of the seed ([draft.md](draft.md)) |

That is one method per feature (`reflected`) that implements the table; the regeneration calls it for an instance with reversal of orientation, not for a rigid motion.

Component patterns of an assembly place their instances by the same motions: `PatternLayout::instances` is the one function the feature and the component pattern call ([assemblies.md](assemblies.md), section Patterns and mirrors of components).

## Costs

- **Bodies:** per instance and body one copy, O(objects of the body), plus O(faces of the World) for finding. With k bodies and N instances O(k · N · objects). The motions are data (one `Transform` per instance), no allocation per object. The check for coinciding instances sorts the images of the center of the box by x and compares only instances whose centers lie within the linear resolution in x: O(N log N) plus 8 points per compared pair.
- **Features:** N times the regeneration of the seed features, with their Booleans. The moved sketch is a new frame, not a copy of the geometry.
- **Geometry pattern:** the tools once, N copies and one Boolean per body of the scope with all N tools.
- **Vary sketch, dimension increments:** additionally one solve of the sketch per instance.

## Stages

1. **Bodies** (built): sections 1 to 4, 6, 7; protocol, file, UI. The operation of the copies (section 5) built for pattern and mirror, in protocol (`Seed::Bodies.operation`), file (`operation`; older files with `merge` are read as Add) and UI (operation with scope at the seeds as for the extrude).
2. **Instances to Skip in the UI** (built, section 10): `PatternFeature::markers`, the markers in the reply to the preview, markers in the viewer, list on the page.
3. **Features as seed** for pattern and mirror (built, sections 8 and 17): `Seed` and the regeneration as a copy in `pm-features` (`seed.rs`), the one place of the names (`Creator`, `CopyOf`, `Name::substituted`), `Feature::reflect`, error `InstanceFailed` as `FeatureError::Instance`, protocol (`Seed`), file, UI (choice features/bodies, features by click in the tree or on one of their faces: the kernel names in the view for each face its feature, `Name::owning_feature`).
   **Geometry pattern** (section 9) is still open.
4. **Propagate visual properties** (built, section 15), for pattern and mirror; kernel, protocol, file, UI (checkbox at the seeds).
5. **Reference Geometry** (built, section 14): `Seed::Planes`, protocol, file, UI (kind "planes", selection in the view or in the tree).
6. **Up to reference** (built, section 11): `UpTo` per linear direction, protocol, file, UI.
7. **Instances to Vary** (section 12): spacing increment, dimension increments (parameters of the seed features and dimensions of their sketches) and modified instances (values and positions of their own) built.
8. **Dimension as direction, Vary sketch** (built, section 13).
9. **Faces to Pattern** (section 16), after a document of its own.

Every stage has kernel, protocol, file and UI and keeps main green.

### Open points

- Whether they may occur together in one pattern is to be checked; until then a pattern has one kind.

## Not in this rebuild

Features of their own with a document of their own, which determine the motions differently and take over everything else (seeds, names, skip, failure) from here: Sketch Patterns, Curve Driven, Sketch Driven, Table Driven, Fill and Variable Pattern. A reference axis as a feature (section 14 and the table in section 2 then take it up).
