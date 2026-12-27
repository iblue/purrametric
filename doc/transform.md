# Transform: moving, copying and scaling bodies, sketches and construction objects

This document specifies how the feature Transform moves bodies, sketches, construction planes and construction points: which motions there are, what determines them, what happens to the names of a moved and of a copied object, what goes along with it and where the feature fails. The model is the operation `transform` of CADFS ([library-goal.md](library-goal.md)). How the code is documented is in [writing-docs.md](writing-docs.md).

## Goal

A part can translate, rotate and uniformly scale bodies (solids and sheets), in place or as a copy. The programs of the library write this as `transform` with `transformType` and `makeCopy`; 101 parts fail on it first, 189 use it.

A part can also move a sketch or a construction object (plane, point) to another place, so that the features after the transform use it there (section 7). The library has no such case: all 20,609 `transform` calls of its programs move bodies only; the need comes from modelling in the app.

What a copy under a motion needs is in place: mirror and pattern copy bodies (`World::copy_body`), move them (`World::transform_body`) and name them after their originals (`copies::image`, `CopyOf`). Transform uses the same functions, not a second version.

## Principle

### 1. A transformation is a similarity

A transform feature determines exactly one map T: a translation, a rotation or a uniform scaling. T acts the same on every selected body. What the bodies are does not change: a solid stays a solid, a sheet a sheet; faces, edges and vertices keep their topology, only their geometry is replaced by its image under T.

| Motion | Inputs | T |
|---|---|---|
| Translate | vector v (mm, world coordinates) | p ↦ p + v |
| Along | direction d (`AxisChoice`), distance s ≥ 0, Reverse | p ↦ p ± s · d |
| Between | point a, point b (`PointChoice`) | p ↦ p + (b − a) |
| Rotate | axis (`AxisChoice`, must give a line), angle θ, Reverse | rotation about the axis by ±θ, right-handed about its direction |
| Scale | center c (`PointChoice`), factor k > 0 | p ↦ c + k · (p − c) |

Direction and axis follow the one rule of `AxisChoice` ([pattern.md](pattern.md), section 2): a straight edge or line gives its line, a circle its axis, a surface of revolution its axis, a planar face or construction plane its normal. Along takes the direction of either, Rotate needs a line. Reverse reverses the direction or the sense of rotation. The angle has a sign; a negative angle turns the other way, 0 is allowed. The vector may be zero: that is a copy in place (`TransformType.COPY`) or a motion that changes nothing.

A base plane cannot be selected as a direction, as with the pattern: its normal is a base axis (Top Z, Front −Y, Right X), `BasePlane::normal_axis` gives it with its sign.

Rotation and translation are rigid motions; scaling is a similarity that changes lengths by k. Both are the same rule (T acts on the geometry); but scaling requires that every curve and every surface have an image under a similarity, whose parameter may change linearly in the process (section 6).

### 2. Moving or copying

A flag `copy` decides what becomes of the image:

- **Moving** (`copy` off): the body itself is replaced by its image. It keeps its ID, its place in the order of the bodies and every name: that of the body, of each face, edge and vertex. Later references to it and its objects stay valid and find it at its new place.
- **Copying** (`copy` on): the original stays as it is. The image is a new body after the existing ones, in the order of the names of the originals, named like the copy of a mirror (`copies::image`): the body and each face `Transform n · Copy(x)` with the name x of the original, a prescribed name of an edge or a vertex likewise, every other one at the end of the feature from the names of the faces around it. A transform makes one copy per body, like a mirror; its name has no instance.

An image is not united with other bodies, not even if it touches or penetrates them: Transform is not a Boolean operation. Two bodies that penetrate each other afterwards stay two bodies.

### 3. What goes along and what stays

What belongs to a body goes with it; what does not belong to it stays.

| Object | Moving | Copying |
|---|---|---|
| geometry of the faces, edges, vertices | image under T | copy with the image under T |
| names | stay | `Copy` of the original (section 2) |
| looks (appearance by names) | stay, the names stay | the copy takes the looks of its original (`State::propagate`) |
| cosmetic threads | the placement of every hole whose faces lie on a moved body is moved with T | every thread with a face on a copied body is copied for the copy (`copy_threads`, like mirror and pattern with propagate) |
| sketches, construction planes and points that are not selected | stay | stay |
| other bodies | stay | stay |

The copy takes over everything its original carries, without an option: a copied body is the same part at a different place. That is the difference from mirror and pattern, which have propagate visual properties for this.

A hole that a hole feature drilled through several bodies has a placement with faces on each of these bodies. If only some of them are moved, the thread can lie on only one axis: it stays where the faces stay. A thread has one axis per hole; that is a limit of the model of the threads, not a rule of the transform.

### 4. Order of resolution

All references are resolved in the state before the feature: the bodies, the direction, the axis, the points. If an axis lies on an edge of the body that moves, the edge at its place before the motion applies. Then T is determined once and applied to every body.

### 5. As the seed feature of a pattern or mirror

A transform of bodies that a seed feature created is itself a possible seed feature (rule 2 of `seed.rs`: it references an object of an earlier seed feature). In the copy, rule 3 applies: direction, axis and points are resolved anew, a reference to an object of a seed feature names its copy; a vector and a factor are numbers and stay. Under a reflection the sense of rotation of a rotation reverses (`Feature::reflect`), as with revolve; the mirror takes the axis along, but not its sense of rotation.

### 6. Scaling

**Rule.** T is a similarity p ↦ s · Q p + b with the factor s > 0 and Q orthogonal (`Transform`). The image of every curve and every surface under T has the same type; every length of its definition (radius, semi-axis, position) is multiplied by s, every angle stays, every direction is rotated by Q. Every parameter that measures a length is multiplied by s, every other one (an angle, a free parameter) stays: the image C′ of a curve satisfies C′(k · t) = T(C(t)), the image S′ of a surface S′(k_u · u, k_v · v) = T(S(u, v)), with the parameter factors k ∈ {1, s} that the type fixes (`CurveEval::parameter_is_length`, `SurfaceEval::parameters_are_lengths`). A rigid motion is the case s = 1: all factors 1, the parametrization stays, as before.

| Type | Parameter | Factor | Image |
|---|---|---|---|
| Line | arc length t | s | origin T, direction Q |
| Circle | angle | 1 | frame T, radius · s |
| Ellipse | angle | 1 | frame T, semi-axes · s |
| NURBS curve | free | 1 | control points T, knots and weights stay |
| curve on a surface (`SurfaceCurve`) | that of its PCurve | 1 | surface T, PCurve mapped with the factors of the surface (see below) |
| Plane | u, v lengths | (s, s) | frame T |
| Cylinder | u angle, v length along the axis | (1, s) | frame T, radius · s |
| Cone | u angle, v length along the ruling | (1, s) | frame T, radius · s, half opening angle stays |
| Sphere | angles | (1, 1) | frame T, radius · s |
| Torus | angles | (1, 1) | frame T, both radii · s |
| NURBS surface | free | (1, 1) | control points T |
| Extrusion | u that of the profile, v length | (k of the profile, s) | profile T, direction Q |
| Sweep | u that of the profile, v that of the spine | (k of the profile, k of the spine) | profile and spine T, direction Q, parameter `at` · k of the spine, twist rate / s (radians per length), whole turns stay |
| Loft | u ∈ [0, 1], v the knots | (1, 1) | each section T, its map u ↦ t of the curve with the factor of its curve |
| Guided Loft | as Loft | (1, 1) | loft as above, each guide T with its chain (see below), centers and kept points T, normals Q |
| Blend | u the parameter of the edge of the definition, v angle or chord | (1, 1) | the placement followed by T (see below) |

A chain (`CurveChain`) has as its parameter the arc length from the first joint (section in the module): factor s, except for a single piece, which keeps the parameter of its curve (its factor).

A blend lies in space with its placement; fit, supports and edge stay in the space of the definition. The image under a scaling is the placement followed by T, and with it the placement carries the factor s. The fit is not computed again and u keeps its values, so every PCurve of a Lane on the blend stays as it is.

- **Searches** (the nearest point, the foot on the centers, the section through a point, the proof of the tube) run in the space of the definition. A tolerance, an accuracy or a distance of the World goes in divided by s (`BlendSurface::length_in_definition`), a distance comes out multiplied by s (`length_in_world`).
- **Lengths handed out** (the radius of the tube, the distances, the errors of the fit, the length of the centers) are those of the World. A bound of a derivative is multiplied by the norm of the placement rounded up, not by s: a bound must not lie below the true stretch by a rounding.
- **Ratios stay.** How fast a section moves along its axis per u is the sine of an angle, since u is a length along the edge of the definition. A band folds exactly where the unscaled one does.
- **Contacts** have their places in the parameters of the image of the support, which are s times those of the support where they are lengths. The supports of the definition themselves keep their parameters.
- **The line of the centers** of a straight round is no `Line` under a scaling: its parameter would be a length of the World and u is not. The quintic of the fit takes its place.

The alternative, a definition with every length multiplied by s, would have to fit again or to scale the net, the ends of its chunks and the continuation of the edge, and would meet the accuracy of the fit only by a new proof. The price of the placement: the error of the fit grows by s in the World, as the tolerances of the Edges and Vertices of the Body do under the same scaling.

**Topology** (`World::transform_body`, the one place that moves bodies):

- Vertex: point T, tolerance · s.
- Edge: curve as above, range [k · t0, k · t1] with the factor k of its curve, tolerance · s.
- Lane: its PCurve p (parameter of the edge, values in (u, v) of the face) becomes q(t′) = D · p(t′ / k) with k the factor of the edge and D = diag(k_u, k_v) that of the surface (`PCurve::mapped`). Line2 and NURBS2 map every D and k. Circle2, Ellipse2 and Sinusoid2 have an angle as their parameter; they lie only on edges with an angular parameter (k = 1). Circle2 and Ellipse2 map a D with k_u = k_v; a D with k_u ≠ k_v turns them into an ellipse with oblique semi-diameters, which no type of the PCurves represents: that is a clean failure (`TransformError::PCurveUnmapped`), not a case that occurs in the model as long as such PCurves lie only on surfaces with equal factors (Plane, Sphere, Torus, NURBS, Blend).
- Face: surface as above; the cross section of a blend (`BlendSection`) has lengths, most of them as laws (radius, offsets, the lengths of a chamfer from its Edge): multiplied by s, the shares of the arc length and the angle of a chamfer stay; a mirror additionally swaps the sides of a chamfer as before.

A rigid motion is the special case s = 1 of every row; the tests check the image of every type under a similarity against T(C(t)) or T(S(u, v)) and the rigid motion as a case of it.

**Scaled smallness.** A scaling with s < 1 can bring an edge below the minimum size or move faces closer than the resolution; the kernel checks this after the feature as after any other (`CheckError::EdgeTooShort`). The same geometry with the dimensions of the result would be just as small.

### 7. Sketches and construction objects

> **Proposed, not signed off.** Decisions D1 to D3 under Open points are open; the text below assumes the recommended answers.
>
> **Sketches are moved and copied otherwise.** A sketch is moved, copied or linked by its own feature, Transform Sketch, as [sketch-copies.md](sketch-copies.md) specifies. The rows of sketches below are superseded by it, and the Transform feature moves no sketch. What remains open here are the construction planes and points.

**Rule.** The objects of a transform are the objects of the part that have a place in space of their own: bodies, sketches, construction planes and construction points. Every selected object is replaced by its image under T, by what it is; nothing that is not selected moves. What an object lies on or was made from does not move with it, and what lies on it or was made from it does not either: a sketch on a moved plane or on a face of a moved body stays, a plane offset from a moved plane stays, a body extruded from a moved sketch stays. Each of them was placed when its feature regenerated, and a transform after it does not regenerate it. The features after the transform see the moved object at its new place. This is the rule of section 3 (what belongs to an object goes with it, what does not stay), applied to every kind of object.

| Object | Image under T (p ↦ s · Q p + b) | Moving | Copying |
|---|---|---|---|
| Body | section 6 | `World::transform_body`; every name stays | `copies::image` (section 2) |
| Construction plane | the plane through T(o) with the normal Q n; its frame by the rule of the planes (`ChosenPlane::free`, `ChosenPlane::frame`), as for the copy of a plane by a pattern | the entry is replaced; name and place among the planes stay | a new plane `Transform n · Copy(x)` after the existing ones, as a pattern copies a plane |
| Construction point | T(p) | the entry is replaced; name and place stay | a new point `Transform n · Copy(x)` after the existing ones |
| Sketch, rigid motion (s = 1) | the frame becomes the image of the frame (`Frame::transformed`); the geometry in the frame stays, also the geometry derived from the model | the entry is replaced (`State::move_sketch`, as for the copy of a seed feature); the names of the sketch and of all its objects stay | D1 |
| Sketch, scaling (s ≠ 1) | origin T(o), axes Q x, Q y, Q z; the geometry in the frame scaled by s about the origin of the frame | D2 | D1 |
| Surface Sketch ([surface-sketch.md](surface-sketch.md)) | none: it lies on its Faces, which do not move with it, so a moved Surface Sketch would no longer lie on them | refused: `ParameterError::SketchOnFaces`, naming the sketch | refused, the same |

The row of the scaled sketch follows from T(o + a · x + b · y) = T(o) + s · (a · Q x + b · Q y): the frame moves rigidly and the coordinates in it are multiplied by s. A plane and a point have no size, so a scaling only moves them. The frame of a plane is a function of the plane (the invariant of `PlaneEntry`), not a coordinate system of its own: a rotation about the normal of a plane leaves it as it is, and a sketch placed on the plane later takes its x axis by the rule of the planes.

**Resolution.** All objects are resolved in the state before the feature (section 4): a body with `Need::Many` (the pieces of a split body go together), a sketch, a plane and a point with `Need::One`. Selecting the same object twice moves it once. An object of the motion (an axis on a line of a moved sketch, a point on a moved plane) counts where it is before.

**Looks, visibility, threads.** A moved object keeps its name, so everything attached to it by name stays attached (hidden stays hidden). Sketches and construction objects carry no threads.

**As a seed feature** (section 5): a transform of a sketch or a construction object is a seed feature by the same rules as one of a body.

**Data.** The feature holds one list of objects (`objects`, references of the kinds Body, Sketch, Plane, Point) instead of `bodies`. The file format reads `bodies` of older files as `objects` (same meaning, fewer kinds); an older kernel refuses a file with `objects` as an unknown field, so the format keeps its version. The app has one selection box: a face picks its body, a curve, point or region of a sketch picks its sketch, a construction plane or point picks itself. The command is available as soon as the part has an object to move.

A component's pose in an assembly is a rigid motion as well, but of a placement, not of geometry: moving bodies inside a part stays this feature, moving a component changes its pose ([assemblies.md](assemblies.md)).

## Cases and errors

| Case | Result |
|---|---|
| body reference does not resolve | `FeatureError::Reference` |
| no objects | `ParameterError::TooFewObjects` (replaces `TooFewBodies` for the transform) |
| a reference of another kind (a face, an edge, a region) | `FeatureError::Reference` with `WrongKind`; the app turns a pick into its body or sketch before |
| the same object selected several times | moved or copied once |
| a sketch on a moved plane or face, a plane offset from a moved plane | stays (section 7) |
| a sketch with `copy` | D1 |
| a Surface Sketch, moved or copied | `ParameterError::SketchOnFaces`, naming the sketch (section 7) |
| Scale with a sketch | D2 |
| Along: the object gives no direction | `ParameterError::NoDirection` |
| Rotate: the object gives no line (planar face, plane, nothing) | `ParameterError::NoAxisLine` |
| Along: distance below 0 or not a number | `ParameterError::DistanceNegative` |
| Translate, Rotate: a component of the vector or the angle is not a finite number | `ParameterError::MotionUndetermined` |
| Between: a = b | translation by 0 |
| vector 0, angle 0 | T is the identity; moved, nothing changes, copied, a copy arises at the place of the original |
| copy touches or penetrates a body | two bodies, no error |
| copy of a sheet | a sheet |
| edge below the minimum size | rigid motions preserve lengths; a scaling with s < 1 can create it, the check after the feature reports it (`CheckError::EdgeTooShort`) |
| Scale: factor ≤ 0 or not a finite number | `ParameterError::ScaleNotPositive` |
| Scale: a surface (blend), a curve or a PCurve has no image, or a tolerance grows beyond the limit (section 6) | `OperationError::Image` (`Operation.Image.Surface`, `.Curve`, `.Tolerance`) with the object |

## Translation of the programs

`transform(context, id, {…})` becomes a transform feature; the translator is in `translator/transform.rs`.

| `transformType` | Parameters | Motion |
|---|---|---|
| `TRANSLATION_3D` | `dx`, `dy`, `dz` | Translate (dx, dy, dz) |
| `TRANSLATION_DISTANCE` | `transformDirection`, `distance`, `oppositeDirection` | Along; a base plane gives its normal as a base axis |
| `TRANSLATION_ENTITY` | `transformLine` (a line of a sketch or two points), `oppositeDirectionEntity` | Between: from the start to the end of the line or from the first to the second point; Reverse swaps the points |
| `ROTATION` | `transformAxis`, `angle`, `oppositeDirection` | Rotate |
| `SCALE_UNIFORMLY` | `scale`, `scalePoint` | Scale about the point with the factor |
| `COPY` | – | Translate by 0, copied |

**Direction of an edge.** An axis or direction from a line or edge has in the program the direction CADFS gives the curve, and that is not always that of the kernel. The same rule applies as for the imprints (`Builder::swept_reversal`): a rail between two sides of the same sweep (the straight edge of an extrusion that a vertex of the profile sweeps) runs against the motion there, in the kernel with it; a cap edge has the direction of its entity; a line of a sketch runs from start to end, in both systems. Where the directions diverge, the translator reverses Reverse. The rule applies equally to Rotate and Along of the transform and to the axis of the circular pattern (`Builder::axis_object`). Measured: the parts 00459903 (rotation about a rail) and 00877838 (translation along a rail) build like CADFS only with it.

`makeCopy` true copies, otherwise it moves; `COPY` always copies. Later queries name a copy like that of a mirror: `makeQuery(id + "F8.opPattern", "COPY", …, {"derivedFrom": q, "instanceName": "1"})` is the copy of the body, face or edge that q names, seen through the copy of the transform (`Builder::copy_query`). A moved body keeps its names; the queries of its objects do not change.

## Open points

D1 to D3 are the decisions of section 7, to be signed off before code is written.

- **D1. Copy of a sketch.** Decided otherwise: a copy of a sketch is the feature Transform Sketch, whose copy is named after it ([sketch-copies.md](sketch-copies.md)), not an object of a Transform. The proposal was: a copy would be a sketch of its own, `Transform n · Copy(Sketch k)`, every object in it `Copy` of its original. Today a sketch is identified by the name of its feature: its objects are numbered under that name, `State::candidates` finds the objects of a sketch through the features in a name, `Name::smallest_sketch` orders by it, and the views and the app show a sketch as a feature of the tree. A copied sketch is no feature; it needs a renaming of all names of a sketch in `pm-sketch` and every place that finds a sketch by its feature. Recommended: not now; a sketch with `copy` fails with `ParameterError::SketchNotCopied` naming the sketch, and the rebuild is an open point of its own.
- **D2. Scaling a sketch.** The image needs the geometry of the sketch scaled by s (points, radii, every length dimension; angles stay; the derived geometry likewise), a `Sketch::scaled` in `pm-sketch`, so that the scaled sketch is again a solved sketch whose dimensions it satisfies. Recommended: build it, after the open work in `pm-sketch` (spatial sketches) is committed; until then a scaling with a sketch fails with `ParameterError::SketchNotScaled`. Alternative: always a clean failure.
- **D3. Construction points.** They follow from the same rule at the cost of one row. Recommended: included.

1. **Threads under a scaling:** the placement of a cosmetic thread follows T, its data (nominal diameter, pitch, depth) stay; a scaled hole then carries a thread that no longer fits. Whether it is dropped, scaled along or stays is a decision about manufacturing data, not one of geometry.
2. **Axis of a side face:** the axis of a cylinder that an extrusion makes from a circle is in the kernel the normal of the circle, independently of the direction of the extrusion. In CADFS, in the only observed case (00873734, extrusion against the normal of the sketch, rotation by 5°), it ran the opposite way, i.e. with the extrusion. One case carries no rule; whether the axis there follows the motion or always runs against the kernel is decided only by a second case with an extrusion along the normal.

## History

- 11-22: scaling built (section 6) for all types except the blend. Of the 20 parts `Unsupported transform transformType SCALE_UNIFORMLY`, 16 are correct; 00788829 fails at the blend (`Operation.Image.Surface`), 00141417 at an imprint query, 00162784 at the reference, 00617065 at a query `SWEPT_BODY`. 395 correct parts (300 random, all 96 with `transform`) and 200 of the original models: no regression.
- 12-26: scaling built for the blend as well.
