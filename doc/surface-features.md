# Surfaces from Extrude, Revolve, Sweep and Loft

This document specifies how the four features that move the profile of a sketch also build sheet bodies besides solids: from closed and from open contours, with the same feature. It names the goal, the principle, the tables of cases and the stages of the rebuild. How the code is documented is in [writing-docs.md](writing-docs.md).

## Goal

Extrude, Revolve, Sweep and Loft have a result kind: solid or surface. As a surface the feature moves the contours of its profile, open or closed, and builds sheet bodies from them. It stays the same feature with the same names: whoever switches between solid and surface keeps the references to the side faces.

Everything a sheet needs after its creation is already in place: `BodyKind::Sheet`, the namer for boundary edges, `BodyView.solid`, the viewer, the feature tree, mass properties, mirror. Missing are a feature that creates a sheet, and in the kernel a profile that is not a face.

## Principle

### 1. The dimension of the profile determines the kind of the result

A sweep is the product of a profile with a path: each cell of the result is the product of a cell of the profile with a cell of the path.

| Profile | × joint of the path | × segment of the path |
|---|---|---|
| vertex | vertex (copy) | edge (side edge) |
| edge | edge (copy) | face (side face) |
| face | face (cap at the ends of an open path) | the volume |

A profile with a face gives a solid, a profile of curves only a sheet. It is the same product and the same code; the profile of curves lacks the third row. The loft follows the same rule with its sections instead of a moved profile. A third kind of result, the thin feature, gives the curves a face before the product: the wall of their contours, the area between their offsets to both sides, is a profile with a face like a region and sweeps a solid ([thin-features.md](thin-features.md)). Everything else follows from this, without a rule of its own:

- **No caps.** A sheet has boundary edges at both ends of an open path, the copies of the edges of the profile.
- **What no segment moves does not belong to the result.** An edge on the axis of every segment creates no side face; in the solid the caps hold its copy, without caps nothing holds it. The same applies to a vertex that has no edge left.
- **Each connected piece is a body of its own.** A sheet has exactly one shell. Two contours, or a contour that falls apart at an edge on the axis, give several sheets, all with the name `Body()` of the feature; the namer distinguishes them like several tools of a solid.
- **Orientation like the side faces of the solid.** The rule of side faces stays unchanged: the area of the profile lies to the left of the contour, seen from the side of the normal of the profile plane. So the front side of a sheet points to the right of the running direction. For the loop of a region that is away from the region, just as for the solid, independently of the direction of the sweep.
- **A cell moves across itself.** A product cell exists where its factor moves across itself: a face through its plane, an edge across its tangent. A profile of curves therefore also sweeps a sheet where it stays in its plane, an edge across itself within it: a line moved by a vector in its plane gives the parallelogram between them. The front of such a sheet is the product of its contour with the motion, where through the plane it is the right of the contour (*signed off by the user on 2026-12-08*; rule, cases and limits: [sweep.md](sweep.md), section 3a).

### 2. The profile of curves is not a body

The topology knows only solids and sheets, no wire bodies; that stays so. The profile of curves comes as data: contours in a plane (`ProfileContour`: segments with their corners, closed or open), as `planar_sheet` gets its loops. `curve_profile` creates from them vertices and edges without a face and without a body in the World (`CurveProfile`), the three `*_curves` form the product, and whoever created the profile removes it afterwards with `remove_curve_profile`, just as the feature removes the sheet of a profile with a face after the sweep. A World with edges without a body is not valid; the profile therefore lives only within a feature, between two operations.

So the cells (`SweepCell`) and the callbacks for names stay the same as for the profile with a face: the edges of the profile carry the names of their entities, the vertices at the ends of an open contour the names of their points, and an error names the edges of the profile as long as it lives.

### 3. One feature, one result kind

Each of the four features has a profile, a list of references in the order of selection, and instead of `operation` a `result`:

| `ProfileResult` | References of the profile | What is moved | Result |
|---|---|---|---|
| `Solid(ToolOperation)` | regions | their areas (neighboring ones united, as before) | one tool per profile; `NewBody`, `Add`, `Remove`, `Intersect` as before |
| `Surface` | regions and curves (entities of a sketch) | the contours: the loops of the profiles of the regions (outer contour and holes) and the chains of the curves | one sheet per connected piece, always new bodies |

A curve encloses no area: in the profile of a solid it fails as a reference of the wrong kind (`ReferenceError::WrongKind`), no rule of its own is needed for this. A surface has no scope: connecting sheets with other bodies or trimming them are tools of their own (Knit, Trim), not a result kind. The order of the profile counts only for the loft, which reads it as the order of its sections; therefore the profile is one list and not a list of regions next to a list of curves.

This is how a contour arises:

| Source | Contour | Running direction |
|---|---|---|
| region | each loop of the profile (`Sketch::profiles`): pieces of entities up to the intersection points | outer contour counterclockwise, holes clockwise, as for the solid |
| sketch entity | whole entities, connected into chains at common end points (`Sketch::paths`); three entities at one point are an error (`SketchError::NotAChain`) | closed chain counterclockwise (the same side as the loop of a region); open chain as `Sketch::paths` delivers it: from the end of the entity with the smallest name |

All regions and curves of a profile lie in one sketch. Contours may overlap or cross: each is a body of its own, and bodies are independent of each other.

### 4. Names

The names depend only on what the feature creates. Side faces are named the same in both result kinds.

| Cell | Solid | Surface |
|---|---|---|
| side face | `Side(entity[, path entity])` | the same |
| cap | `Start(regions)`, `End(regions)` | dropped |
| copy of an edge at the start of an open path | implicit (between side and start) | `StartEdge(entity)` |
| copy of an edge at the end of an open path | implicit (between side and end) | `EndEdge(entity)` |
| copy of an edge at an inner joint | implicit (between two side faces) | the same |
| side edge at a vertex between two edges | implicit (between two side faces) | the same |
| side edge at the end of an open contour | does not occur | `SideEdge(sketch point[, path entity])` |
| vertices | implicit | implicit (faces and boundary edges, as the namer already does) |

An edge of the profile on a stretch several entities share (a line drawn onto another) is a piece of each: its side face is named once per entity, merged, `Merged(Side(a), Side(b))`, and along a path each part keeps the entity of the segment, `Merged(Side(a, q), Side(b, q))`; `StartEdge` and `EndEdge` likewise ([thin-features.md](thin-features.md#shared-with-the-regions-one-arrangement-for-entities-and-for-any-named-curves)). A stored reference to `Side(a)` relates to the merged face as `Contains` and holds; a stored reference to the merged face relates to `Side(a)` as `Inside` and holds when b is deleted. The side face of an Extrude of a region of a Surface Sketch along an Edge on which several entities lie is named the same way. It was `Side(a, b)` before, one name after all of them: a reference in that form, stored in a part file saved before, is lost. The index of the state finds the Edges and Vertices of a merged face through each of its parts, however many it has ([names.md](names.md)).

The tokens `StartEdge`, `EndEdge` and `SideEdge` already exist. The point of the sketch at the end of an open contour distinguishes the two side edges of a contour made of a single entity.

## Cases

### Extrude: ends

A sheet ends where its profile arrives after the length. An end that trims the tool body would need the intersection of a sheet with a surface or a body; that exists only with Trim.

| End | Solid | Surface |
|---|---|---|
| `Blind`, `Symmetric` | length | length |
| `UpToVertex` | length | length |
| `UpToFace`, plane parallel to the sketch | length | length |
| `ThroughAll` | length from the box of all bodies | the same |
| `UpToFace`, inclined plane or curved surface | tool trimmed at a sheet | `ParameterError::EndTrimsSurface` |
| `UpToNext`, `UpToBody` | tool trimmed at bodies | `ParameterError::EndTrimsSurface` |

The UI does not offer `UpToNext` and `UpToBody` for a surface. `UpToFace` stays selectable, because only the kernel knows whether the surface lies parallel.

### Extrude: a solid ends at a sheet

The column "Solid" above applies regardless of whether the bodies at the end are solids or sheets. **Rule:** the bodies of the end cut the tool; what remains are the pieces that start at the sketch, and they end at the first face they meet.

| Body at the end | cuts a piece into | Consequence |
|---|---|---|
| solid | the part outside and the part inside | as before |
| sheet that reaches across the whole piece | the part before it and the part behind it | the piece ends at the sheet |
| sheet whose boundary lies in the piece | nothing | next to the boundary the tool has no end: `ParameterError::EndNotReached` |
| sheet that does not meet the piece | nothing, the piece stays whole | without effect |

Solids cut first, then each sheet on its own. A sheet whose boundary lies in the remaining piece waits until the other sheets have cut: the part with its boundary may lie behind one of them. So the result does not depend on the order in which the sheets were built. `UpToNext` counts all bodies of the state before the feature, `UpToBody` the selected one, solid or sheet.

`UpToFace` onto a curved face cuts the tool at a sheet on the surface of the face, extended as far as the profile needs it. For this the surface is searched over the parameters of the face, enlarged by the reach of the tool as a step of the parameters (length divided by the speed of the surface in the middle of the face). Parameters are not lengths everywhere: a loft surface runs from 0 to 1 across its sections.

### Extrude: a profile of curves in space

*Signed off; built.* Where the code deviates from the text below, the list "As built" at the end of this section says how.

**Goal:** a surface Extrude takes curves that no planar sketch holds: Edges of bodies, construction curves (a Helix, a Projected Curve, an Edit Curve) and the curves of a spatial sketch, as the old `surfaceExtrude` with `curves` did. In the old corpus (509 files) 5 surface extrudes have `curves`: 3 extrude an Edit Curve, 2 extrude Edges; none has a `direction`. The rule was decided at the sign-off of [curve-features.md](curve-features.md#open-points): a surface Extrude takes the profile a surface Sweep takes, plus `Curve`; its direction is the chosen one, else the normal of the plane its curves lie in (the plane rule of the planar surface, step 1 of `planar.rs`); curves in no plane without a direction fail with `ProfileInNoPlane`; the ends are lengths, as for every surface. This section states that rule against the code. One point deviates from its letter and is marked **(deviation)**; what the code lacks is listed at the end.

**Principle: a profile of curves is extruded as the profile of a sketch on its plane.** The plane of the profile takes the place of the plane of the sketch everywhere: the direction is turned to its side, the front of a sheet lies right of its contour seen from its normal, the start plane and every height of an end are measured from it ([extrude-start-draft.md](extrude-start-draft.md), sections 1, 7 and 8). A planar sketch is the case in which the sketch gives that plane. From this:

1. **The profile** is what the surface Sweep takes ([sweep.md](sweep.md), section 5), plus construction Curves and entities of a [Surface Sketch](surface-sketch.md). Choose the regions and entities of one planar or spatial sketch, the entities of one Surface Sketch, or curves of the model, Edges of bodies and construction curves. Curves form a chain only through the ends they share, never by coinciding in space, as the sections of a Loft do (principle 1 of "Edges as sections" below): the entities of a sketch at its points (`Sketch::contours`), Edges at their Vertices (`World::edge_chains`), the pieces of a construction curve at its joints. A chain runs as it is formed: a contour of a sketch as `Sketch::contours` runs it (a closed chain counterclockwise about the normal of a planar sketch), a chain of Edges as `World::edge_chains` starts it, along its first Edge, a construction curve as the curve runs. Every chain is a contour and sweeps a sheet of its own (principle 1). The curves of a sketch are not mixed with curves of the model (`ProfileOfSketchAndEdges`, as for the Sweep); Edges and construction curves are, each a contour apart.
2. **The plane.** A planar sketch gives its plane. Whether other curves lie in a plane is decided by the one function that decides it for the planar surface and the Sweep's profile as well (`Plane::of_curves`, new in `pm-geometry`): the plane through their samples, and every curve within its tolerance of it by a bound that holds between the samples (the hull of a NURBS piece, the closed form of a line or a conic, the box of a Curve on a Surface), three-valued where that bound lies within its precision of the tolerance. Curves on one line lie in many planes, curves off that plane in none. For both the chosen direction d picks the plane it leaves most steeply among those through the curves, as the Sweep and the Loft take a straight profile across their course: through the line, with the normal the part of d across it; for curves in no plane the plane across d, over which the Extrude reads them as the Loft reads a section of Edges in no plane over its best-fit plane, by their images along the normal. A line along d lies in no plane d leaves: `ProfileAlongPath`. Without a chosen direction such curves give no plane: `ProfileInNoPlane`.
3. **The side and the direction: one of two things tells them, and which one is known from the feature**, not from a measured quantity: the side must go along with the profile under every rigid motion and turn over under a reflection, as the profile does.
   - A **planar sketch** tells its side by its normal, and a chosen direction is turned to it, reversed with `flip` ([extrude-start-draft.md](extrude-start-draft.md), section 7). As built.
   - Curves without a sketch plane (Edges, construction curves, the entities of a spatial sketch) **with a chosen direction**: the direction is taken as it is given, and `flip` reverses it. The plane they lie in, where they have one, is faced along it; curves on one line and curves in no plane get their plane from it (principle 2). No area is asked.
   - Curves without a sketch plane **without a direction**: the sense of their contours tells the side. The normal N of their plane is turned so that the area the contours enclose seen from N, each open one closed by its chord, summed with sign, is positive (`PlanarLoop::signed_area`), as the Loft faces a closed section of Edges so that it runs counterclockwise; the direction is N, reversed with `flip`. Where the contours enclose no area there is no side: `ProfileWithoutSide` (new). That is inherent, not a gap: a line and a symmetric S have no side. **(deviation)** The sign-off names the normal of the plane rule. That normal is taken from the order of the sample points (`Plane::through_points`), which a rigid motion does not carry along (for a circle two samples lie equally far from the first, and the rounding of their two distances picks the side), and a normal taken from the axes of the world would not either. The sense of the contours moves with them and turns over under a reflection.
   - For **Surface Sketch entities**, assemble the contours in the flat, then lift each segment to its whole image on the Faces. This uses the same placement as a Sweep path. Reversing travel reverses the order of the pieces and travel on each. A converted Curve uses its original image. A missing interval gives `LeavesFaces` with the source entity. Keep the names of the open ends and give each piece the name of its source entity. A nonplanar contour defaults to the normal of the tangent plane at the sketch origin. The entire sheet travels along one vector. Selecting regions instead uses solid Extrude along the varying normals of the Faces. Lifting costs one image per segment and linear storage in the number of pieces. Building the profile and finding its plane use the same operations as for construction Curves.
   - For a single **Projected Curve in no plane**, the direction defaults to the normal of the projection plane, reversed for a projection against the normal. It is the same direction as the projection arrow. The feature keeps this unit vector in the regenerated Curve entry (one optional vector per construction Curve, constant-time lookup). It follows changes to the projection without an extra reference or a change to the part file. The same test for a tangent along the extrusion applies after a rebuild of the Curve. If the Curve lies in a plane, the contour rule above still applies. An explicit direction takes precedence in all cases.
4. **The direction** d is then the one principle 3 gives. Every length is measured along d. A **reflection** follows the rule of the pattern ([pattern.md](pattern.md), "A reflection reverses the orientation"): `Feature::reflect` reverses `flip` where the side is the normal of a sketch or the sense of contours, and keeps it where a direction is chosen for curves without a sketch plane, an input the reflection takes along with its object. Which case holds is known from the references of the feature and the sketch they name. A direction whose object lies outside the seed is not mirrored, for this feature as for every other (rule 3 of the seed, [pattern.md](pattern.md)).
5. **The sheet exists where every point of it arises once**, from one point of its contour and one length (the last point of principle 1, for a translation): every point of a contour moves across its curve, its tangent never runs along d, and no two points of one contour lie on a line along d within the length of the side, b − a, of each other. Where the height of d over the plane reaches the minimum size ([sweep.md](sweep.md), section 3a, rule 1), the first holds by itself for curves in the plane, and the second says that the contour neither crosses nor touches itself. Within the plane both are rule 2 of section 3a: `TooShort` and `Folds`. For curves read over the plane across d both are checked: `TooShort` with the narrowest width where a tangent runs along d, `CrossesItself` (new) where two points come within the length. A Helix extruded along its axis by less than its pitch is a band; by its pitch or more it covers itself. Contours apart may cross each other: each is a body of its own (principle 1).
6. **The ends are lengths**: the table "Extrude: ends" above holds for the plane of the profile. An end at an object is a length where the whole profile reaches the object after one length: a profile in its plane reaches the plane through a Vertex, or a planar Face parallel to it, at once. A profile read over the plane across d does not: an end at a Vertex or a Face fails for it with `EndTrimsSurface`; Blind, Symmetric and Through All are lengths. Its start plane is the plane across d through its point lowest along d; for a profile in its plane that is the plane itself. A start offset moves the profile by s · d, an offset at an end moves the object as for a sketch, a draft fails with `DraftOnSurface`, as for every surface.
7. **Names** are those of every surface Extrude (principle 4), after the source of each edge of the profile: the entities of its segment for a sketch (`EdgeNames::Entities`), the name of the Edge (`EdgeNames::Edges`), the name of the piece of a construction curve (as an Edge's, one source). `SideEdge` at the end of an open contour carries the point there: the point of the sketch, the name of the Vertex where it has one (otherwise the side edge is implicit), `Start(curve)` or `End(curve)` of a construction curve. A stretch on several curves arises only in a sketch, whose arrangement makes it one segment named after each entity, `Merged(Side(a), Side(b))` ([names.md](names.md)). Edges and construction curves are not arranged with each other: two that lie on each other are two contours and two sheets.

**The plane rule.** Whether curves lie in a plane is decided in one place, `pm-geometry`, by two functions of which the second is the first's bound: `Plane::of_curves(parts, known)` for a set of parts of curves (each a curve, its range and its tolerance), and `Curve::height_against(plane, range, tol)` for one part against a given plane. Every caller that asks whether curves lie in a plane calls one of them; what a caller needs beyond the decision (a side, a best-fit plane, the exact image in the plane) it builds on their result.

- **The plane.** The first of the known planes that holds every part, which keeps its normal; otherwise the plane through samples of the parts (`Plane::through_points`, four per part: its ends and two points between). The samples only lay the plane: whether a part lies in it is decided by the bound below, which holds between the samples. Samples within the tolerance of one line, or of one point, give `CurvesPlane::Straight`: every plane through the line may hold the parts, and a caller that needs one picks it by its own rule and asks again with it as a known plane.
- **The bound** of the largest distance of a part from a plane, by kind of curve:

| Curve | Bound of the distance over the range |
|---|---|
| line | the larger height of its two ends, exact |
| circle, ellipse | the extent of the arc along the normal, a closed form |
| NURBS | the largest height of the points of the hulls of its pieces over the range (the control points of its Bézier pieces, which hold the curve); where that does not lie below the tolerance by the precision, the extent along the normal by branch and bound within the precision (`Nurbs::extent_along_tightly`), plus the precision |
| Curve on a Surface | the boxes of its cells in the frame of the plane, halved up to 8 times where a box reaches beyond the precision; a point beyond it decides at once; boxes that do not come within the precision leave it undecided |

- **The tolerance and the three values.** A part lies in the plane within its own tolerance (that of its Edge, the linear resolution for an exact curve); a set of parts is decided part by part, each against its own. The comparison is three-valued with the precision of the bound, a tenth of the tolerance: `PlaneHeight::In(bound)` below the tolerance, with the bound; `Off` beyond it; `AtTolerance` within the precision of it, which no caller takes for either side. For a set, a part that is `Off` decides `CurvesPlane::Off` before one at the tolerance; otherwise a part at the tolerance gives `CurvesPlane::AtTolerance`.
- **The callers**, and what each does with `Within`:

| Caller | Question | `AtTolerance` |
|---|---|---|
| planar surface (`BoundaryCurve::plane_of`, step 1 of `planar.rs`) | the plane of the boundary | not planar: `PlanarError::NotPlanar` with the piece |
| Sweep and Extrude of curves without a sketch plane (`course_plane`, `ExtrudeFeature`) | the plane of the profile, a straight profile asked again with the plane the course picks | `ProfileInNoPlane` |
| Loft, a section of Edges (`read_curves`) | the plane it is read over; straight sections take theirs from the course | read over the best-fit plane (`CurveFit`), as a section in no plane, which for curves in a plane is that plane within their tolerance |
| plane of one curve (`Curve::plane`): frames of sweeps, drafts, the SubD Sweep, the carriage of chains | a NURBS curve against the plane through its control points, over its knots | in space: the general way of a curve in space, or the failure of the caller that needs a plane (a draft) |
| regions of a 3D sketch (`pm-sketch`, `flat.rs`, [spatial-regions.md](spatial-regions.md)) | the contours of one plane, each part against the plane they come nearest to as a whole, so that no order of the curves decides | no regions: `RegionGap::NotFlat` with the distance |
| the plane a fitted sweep stays in (`SweepMotion::fit_plane`) | the spine and every piece of the rail against the plane of the motion | the motion is fitted without the plane |
| the exact image of a curve in the parameters of a plane (`GeometricAlgorithmsCurve::in_plane`, `on_plane`) | a line and a NURBS curve over the range, a circle and an ellipse over their whole turn, which the image keeps a conic, against the linear resolution; the bound is the move of the image | no exact image: the caller fits one (`pcurve_on`) |

`Curve::plane` lays its own candidate plane, through the control points of a NURBS curve, and calls the decision on it; a curve whose control points span no plane is straight by them, which holds the curve, as they lie within the tolerance of a line. `CurveFit` is no decision: it is the best-fit plane the Loft reads a section in no plane over.

**The planar sketch is the special case.** Its plane and its side are those of the sketch, exactly as today: profile, direction, ends and names do not change. One thing changes: a chain of entities that crosses or touches itself fails with `CrossesItself`; until now the Extrude built a sheet that runs through itself, because nothing asked. The loops of regions never cross themselves (the arrangement of the sketch makes them), so they are not asked.

| Case | Result | Code and error |
|---|---|---|
| **Profile** | | |
| regions and entities of a planar sketch | as today | `Sketch::contours`, the plane of the sketch |
| regions of a spatial sketch, with entities in their plane | as those of a planar sketch in that plane | `SketchEntry::in_plane_of`, [spatial-regions.md](spatial-regions.md) |
| entities of a spatial sketch in a plane, open or closed chains | one sheet per chain; today refused | `Sketch::contours`; was `ProfileInSpace`, which a wall of entities of a spatial sketch keeps |
| one or several chains of Edges, open or closed | one sheet per chain; the Edges stay as they are | `World::edge_chains`, `OperationsWorld::edge_profile` |
| Edges of which more than two meet at a Vertex | fails | `ProfileBranches` |
| a construction curve of one or several pieces | one sheet per curve | `State::curve_pieces`, `OperationsWorld::curve_profile` |
| Edges and construction curves, also where their ends meet | one sheet per chain of Edges and per curve | principle 1 |
| a sketch with Edges or construction curves | fails | `ProfileOfSketchAndEdges` |
| regions or entities of two sketches | fails | `ProfileFromDifferentSketches` |
| regions and entities of a Surface Sketch | fails, as today | `ReferenceError::WrongKind` |
| a point, an object without a curve | fails, as today | `ReferenceError::WrongKind`, `SketchError::WrongEntityKind` |
| Edges or construction curves for a solid or a wall | fails, as today | `ReferenceError::WrongKind` (`ProfileResult::profile_kinds`) |
| **Plane, side and direction** | | |
| a planar sketch, no direction | along the normal of the sketch | as today |
| a planar sketch, a direction | the direction turned to the normal of the sketch | as today |
| curves without a sketch plane in one plane, no direction | along N, faced by the area of the contours; `flip` reverses | `Plane::of_curves`, `PlanarLoop::signed_area` |
| the same, the contours enclose no area (an open S, a line), no direction | fails: no side, inherently | `ProfileWithoutSide` (new) |
| curves without a sketch plane, a direction | along the direction as given, whatever their area; `flip` reverses; their plane faced along it | principle 3 |
| curves on one line, no direction | fails | `ProfileInNoPlane` (`CurvesPlane::Straight` of `Plane::of_curves`) |
| curves on one line, a direction across them | the strip between the line and d, N the part of d across the line | principle 2 |
| curves on one line, a direction along them | fails | `ProfileAlongPath` |
| one Projected Curve in no plane, no direction chosen | read over the plane across the projection direction | the generating projection defines a direction |
| entities of one Surface Sketch in no plane, no direction chosen | read over the plane across the normal at the sketch origin | the placement gives the direction |
| other curves in no plane, no direction | fails | `ProfileInNoPlane` (`CurvesPlane::Off`) |
| curves in no plane, a direction | read over the plane across d, faced along d | principle 2; the check of principle 5 is new |
| a curve at its tolerance from the plane, within the precision of the bound | fails: undecided | `ProfileInNoPlane` (`CurvesPlane::AtTolerance`) |
| a direction oblique to the plane | lengths along d; the planes of the ends parallel to the plane of the profile | extrude-start-draft.md, section 7 |
| a direction in the plane, blind or symmetric lengths from the plane | the sheet in the plane, front t̂ × d | sweep.md, section 3a |
| a direction in the plane, an end at an object, through all or a start offset | fails, as for a sketch | `DirectionInSketchPlane` |
| an object that gives no direction | fails, as for a sketch | `NoDirection` |
| **The sheet** | | |
| a tangent along d somewhere, the profile in the plane and d in it | fails | `TooShort` (`crossing_side`) |
| the same, d leaving the plane | does not occur: every tangent lies in the plane | |
| a tangent along d somewhere, the profile read over the plane | fails | `TooShort` (new check) |
| d along the whole of a straight profile | in a planar sketch the profile stays in its plane: `TooShort`; otherwise no plane: `ProfileAlongPath` | as above |
| a closed contour | a closed band without caps, its front away from the area it encloses where it runs counterclockwise | principle 1 |
| a contour that crosses or touches itself (also an open one whose end lies on its middle), d leaving its plane | fails, also for a chain of a planar sketch | `CrossesItself` (new) |
| the contour crosses the motion to both sides, d in its plane | fails | `Folds` |
| two points of a contour read over the plane on a line along d, nearer than the length | fails | `CrossesItself` (new) |
| the same, farther apart than the length (a Helix by less than its pitch) | a band | principle 5 |
| two contours that cross each other | two sheets that cross | principle 1 |
| **Ends** | | |
| Blind, Symmetric, Two Sides of lengths | lengths along d | as for a sketch |
| Through All | the diagonal of the box plus the margin; a side whose bodies lie behind the start plane goes through nothing | `through_all_length`, `Ahead::nearest_along` |
| Up To Vertex, Up To Face on a plane parallel to the profile, the profile in its plane | the length to that plane | `vertex_length`, `face_end` |
| the same, the profile read over the plane across d | fails | `EndTrimsSurface` |
| Up To Face on an inclined plane or a curved Surface, Up To Next, Up To Body | fails, as for every surface | `EndTrimsSurface` |
| an offset at an end | the object moved along the side, as for a sketch | `end_motion` |
| a start offset | the profile moved by s · d | `ExtrudeStart::Offset` |
| a draft | fails, as for every surface | `DraftOnSurface` |
| **Names** | | |
| side face, copies at the start and the end | `Side(source)`, `StartEdge(source)`, `EndEdge(source)` | `cell_name` |
| side edge at the end of an open contour | `SideEdge(point)`: the point of the sketch, the Vertex, `Start(curve)` or `End(curve)` | `cell_name` |
| side edge at a Vertex without a name | implicit | `cell_name` |
| a copy in a pattern or a mirror | by the rules of the seed (`seed.rs`): an Edge or a construction curve a seed feature made is replaced by its copy, one of the model is resolved again; the copy is the image of the seed's sheet where its curves and its direction are made by seed features | principle 4 |
| a reflection, the side by a sketch or by the sense of contours | `flip` reversed | `Feature::reflect` |
| a reflection, a direction chosen for curves without a sketch plane | `flip` kept: the reflection takes the direction along with its object | `Feature::reflect` |

**Reused and new, by crate:**

| Crate | Reused | New or changed |
|---|---|---|
| `pm-geometry` | `Plane::through_points`, `CurveEval::extent_along`, `Nurbs::extent_along_tightly`, `Curve::projected_along` (the image of a piece along d) | `Plane::of_curves`: whether curves lie in a plane, the one decision of the planar surface, the Sweep's profile and the Extrude (principle 2), from the samples and the plane rule of `planar.rs`, which moves here, with a bound between the samples |
| `pm-geometric-algorithms` | `GeometricAlgorithmsCurve::spine` (the fit of a piece without an exact image), `intersect_curve`, `self_crossings`, `PlanarLoop::signed_area` | the contract of `PlanarLoop::signed_area` names loops off the plane of `normal`: the area of their image along it, which its integral ½ ∫ (C × C′) · n dt already is |
| `pm-topology` | `World::edge_chains` | nothing |
| `pm-operations` | `OperationsWorld::edge_profile`, `curve_profile`, `CurveProfile::on_plane`, `extrude_curves` with `crossing_side` | `extrude_curves` decides principle 5 before it changes the World: the tangent cones of every piece against d, bounded and halved as `crossing_side` does; the meetings of the pieces of each contour by `first_meeting`, which gains the single span that meets itself (`self_crossings`) and returns its meetings, for curves read over the plane taken on their images with the heights of the two points compared to the length; `SweepError::CrossesItself(EdgeId, EdgeId)` (the same Edge twice where one meets itself). Its contract says what is built since section 3a of sweep.md (a vector in the plane) and what is new (a given plane the curves are read over). In `profile.rs`: the side of a profile, the signed area of its contours about a normal, each open one closed by its chord. `BoundaryCurve::plane_of` and step 1 of `planar.rs` call `Plane::of_curves`; so do the Sweep's profile and the Loft's sections of Edges, for which `CurveFit` stays the best-fit plane of a section in no plane |
| `pm-features` | `resolve_profiles`, `swept_sheets`, `swept_curve_sheets`, `EdgeNames`, `cell_name`, `State::curve_pieces`, `State::boundary_curves`, `State::box_of` | `resolve_profiles` takes `Curve` (it panics on it today); the resolution of a surface profile moves from `SweepFeature::resolve_profile` into `tool.rs`, shared by the Sweep and the Extrude; the Extrude's own kinds of a surface profile are those of `ProfileResult::section_kinds` and `Curve`, as principle 6 of curve-features.md lets every field decide (the Sweep and the Loft keep theirs); a construction curve as a `ProfileContour` (its pieces, its joints as corners, `Start` and `End` at the ends of an open one); in `extrude.rs` the plane, side and direction by principles 2 to 4 in `course`, the outline of curves of the model in `Swept` so that `Ahead::profile_box` and `nearest_along` take their pieces, the ends by principle 6; `ParameterError::ProfileWithoutSide`; `Feature::reflect` takes the state, to tell a planar sketch from curves without one; the documentation of `ProfileOfSketchAndEdges`, `ProfileAlongPath`, `ProfileInNoPlane`, `DirectionInSketchPlane` and `EndTrimsSurface` names the Extrude |
| `pm-api`, `pm-protocol` | the codes of the existing errors | `Parameter.ProfileWithoutSide`, `Operation.Sweep.CrossesItself` with the names of the two Edges; the documentation of `FeatureSpec::Extrude::profile`; `PROTOCOL_VERSION` raised |
| file | `extrude` with its list of the profile | nothing: the list holds the names of Edges and curves as of any object |
| UI | `profileFields`, `nameListField` | `CurvePickKind` gains `'curve'`; the profile of a surface Extrude takes curves of sketches, Edges and construction curves; the hint of the field; English and German texts of the field and the two errors |
| `pm-fwpart` | `Builder::curve`, `Builder::axis`, `end_condition` | the translation below |

The chains of the state (`State::curve_chains`, joined in space by `BoundaryCurve::chains`) are not used: they are the rule of a path and of the curve features, which take one chain of whatever is chosen; a profile joins only through shared ends.

**Feature definition:** no new parameter. The profile of a surface may name Edges and construction curves besides regions and entities, in the order of the choice; the order of the references stays: the profile, the objects of the ends, the object of the direction. A reference to an Edge or a curve that is gone fails as every reference does. Protocol: `FeatureSpec::Extrude` unchanged but for its documentation; file: `extrude` unchanged; an older kernel that reads an Extrude of Edges fails it with `ReferenceError::WrongKind`. The numbers that follow a variable ([variables.md](variables.md)) are those of every Extrude: Extent, First, Second, EndOffset, StartOffset; Draft and SecondDraft fail on a surface, Thickness belongs to a wall.

**Contracts:** `ExtrudeFeature::regenerate` gains the errors `ProfileOfSketchAndEdges`, `ProfileBranches`, `ProfileAlongPath`, `ProfileInNoPlane`, `ProfileWithoutSide` and `Operation(Sweep(CrossesItself))`; `ProfileInSpace` stays for a solid and a wall. The shared resolution of a surface profile names its errors once for both features. `extrude_curves`: precondition, the curves lie in the plane of the profile or are read over it (the plane across the vector); errors `TooShort`, `Folds`, `CrossesItself`.

**Costs**, before the World changes: the plane, the samples of every piece (`PLANE_SAMPLES`); the side, an area per contour (a closed form per line, circle, ellipse and NURBS curve without weights, a quadrature for others); the tangents, a cone per cell of every piece; the meetings, O(n²) boxes for the n pieces of a contour, an intersection per pair whose boxes meet and a self-crossing test per piece; for curves read over the plane an image per piece (O(control points), one allocation) or its spine. A profile of Edges has a few dozen pieces; the cost is that of the planar surface on the same curves. The loops of regions skip the meetings.

**UI:** the page of the Extrude takes, as a surface, curves of sketches, Edges and construction curves in its profile, as the page of the Sweep takes curves of sketches and Edges; the rest of the page stays (direction, ends, `flip`, which the kernel's arrow shows through the places of its parameters). No new command.

**The translation of the old `surfaceExtrude`** ([fwpart-compatibility.md](fwpart-compatibility.md), row 17):

| Old field | Meaning in the old code | In the kernel |
|---|---|---|
| `curves` with `sketch` null | the curves, joined end to end in space within 10⁻⁵ mm | the profile: each curve as `Builder::curve` takes it, `edge` the Edge at its located point, `sketchCurve` the entity, `curve` the construction curve the old feature became |
| `sketch`, a 3D sketch | every curve of it that is not for construction | the entities of the spatial sketch |
| `sketch`, a planar sketch | its chains | as today |
| `curves` that mix `sketchCurve` with `edge` or `curve`, or entities of two sketches | one profile | unsupported: the kernel does not mix them |
| `edge` and `curve` whose ends meet | one chain | two sheets (principle 1); no file of the corpus has it |
| `direction` | the picked direction as it is given (`resolve_direction`): a world axis (`axis`), the normal of a standard plane (`std`) or of a plane feature (`feature`), the normal of a planar Face or the axis of a Cylinder, a Cone, a Torus or a Face of revolution (`face`), the line of a straight Edge or the axis of a circular one (`edge`), the line of a sketch from its first point to its second (`sketchLine`) | every kind as the Extrude's chosen direction (`AxisChoice`, extrude-start-draft.md, section 7): `AxisChoice::Base`, the construction plane the standard plane or the plane feature became, the Face, the Edge, the entity; unsupported is an old axis feature, which the kernel's direction cannot name |
| no `direction` | the normal of the old plane of the curves: least squares, its side from a Face in the plane, else the normal of the sketch, else right-handed about the travel, else its largest component positive; no plane: `surfaceExtrudeDirection` | the side of principle 3, `flip` set below |
| `flip` (default false) | reverses the direction | `flip` such that the direction of the translated feature (`Feature::parameter_locations`, the line of its first length, regenerated with `flip` false) runs along the old one: the old direction is the picked one with its old sign where the file tells that sign (a world axis, a standard plane, the frame of a plane feature, the normal of a planar Face from `located.faces`, the points of a sketch line), the normal of the sketch for a sketch without a `direction` (its located frame, as today), and otherwise `located.direction` (new: the unit vector the first side of the old extrusion went along, written by the locator): for curves without a `direction`, and for an Edge or the axis of a Face as the `direction`, whose old sign follows the old curve and surface, which the file does not record |
| `end` (default `blind`), `depth` (default 0) | `blind`; `mid` half each way; `through`; `throughBoth`; `upToFace` and `offsetFromFace` for a planar profile across the direction at a parallel plane by its distance, otherwise trimmed; `upToPoint` for a planar profile across the direction one depth, otherwise trimmed at the plane through the point across the direction; `upToNext` unsupported | as `end_condition` maps them for a sketch, the depth with its expression (`driven_number`). An end the old feature trimmed is unsupported: the profile is not across the direction (curves in no plane, or a `direction` oblique to their plane, where the kernel ends Up To Vertex at the plane parallel to the profile instead), or the Face is slanted or curved (`EndTrimsSurface`) |
| `dir2` | the second direction | `TwoSides` |
| `from` | `offset`: the curves moved by the offset (reversed with its own `flip`) along the picked direction or the plane's normal; `face`: unsupported by the old surface extrude | `ExtrudeStart::Offset`, the offset measured along the kernel's d; with `direction` along the picked axis, not the normal of the sketch |
| `draft`, `draftOut` | walls of closed planar chains across the direction drafted | unsupported (`DraftOnSurface`); no file of the corpus has it |

The corpus: `fill-fillet-gap-195123` (F44, Edit Curve F42, blind 58), `knit-solid-over-a-sliver-below-a-micron` and `fill-ripples-on-strip-202022` (F44, Edit Curve F42 up to a Vertex: a curve of degree 2 with three control points, which lies in a plane, so the end is a length), `thicken-ring-walls-of-a-pipe-cut-210533` (F23, the circle Edge at the end of the sheet of F3, blind 25) and `fill-rim-of-a-tube-swept-from-edges-181736` (F50, twelve Edges of the planar Face of the fill F48, blind 10). None has a `direction`, so every one needs `located.direction`, and their Edges and Edit Curves need the block `located` as every reference does (prerequisite 1). 8 further files extrude a sketch along the base axis y; the translation of `direction` serves them.

**Tests:**

- `pm-geometry`: `Plane::of_curves` for curves in a plane, on a line, off the plane at a sample and between the samples (a NURBS piece whose samples lie in the plane and whose middle does not), a known plane that holds them and one that does not, a circle, an arc, a Curve on a Surface, and a piece at its tolerance (`AtTolerance`).
- `pm-operations`: a piece of a Helix along its axis by less than its pitch is one band of the area of the cylinder strip, by its pitch `CrossesItself`; a zigzag in space along a direction across it gives the length of its image times the length of the extrusion; a curve in space whose tangent runs along d once gives `TooShort`; a figure eight of four lines through its plane gives `CrossesItself` with the first and the third, a cubic with a loop `CrossesItself` with its own Edge twice, an open chain whose end lies on its middle `CrossesItself`; two contours that cross give two sheets; the cases in the plane stay as they are. The side: a circle run either way gives opposite normals, an open arc is closed by its chord, an S gives an area within the tolerance of zero.
- `pm-features`: the four upper Edges of a box without a direction give one band of their sense, `flip` the other way; a circle Edge extruded at several radii keeps its side (the case of the deviation); a loop of Edges, a construction curve and a straight Edge with a direction, the Edges and the curve made by seed features, each in a linear pattern, a circular pattern and a mirror: every copy is the image of the seed's sheet (the Bodies compared by area, centroid, box and the normal of each Face under the motion); the same profile moved rigidly gives the moved sheet; an S of Edges with a chosen direction keeps its side while it is edited through no area; an Edit Curve gives a sheet named `Side(piece)` with `SideEdge(Start(curve))`; a Helix without a direction `ProfileInNoPlane`, with its axis a band, beyond its pitch `CrossesItself`; a straight Edge without a direction `ProfileInNoPlane`, with one across the parallelogram, along it `ProfileAlongPath`; a spatial sketch in a plane a sheet; a sketch with an Edge `ProfileOfSketchAndEdges`; three Edges at a Vertex `ProfileBranches`; an S without a direction `ProfileWithoutSide`, with one a sheet; Up To Vertex of a planar profile of Edges the length to the parallel plane, of a Helix `EndTrimsSurface`; Through All; a start offset; a draft `DraftOnSurface`; a direction in the plane with a blind length the sheet in the plane, with Up To Vertex `DirectionInSketchPlane`; a chain of entities of a planar sketch that crosses itself `CrossesItself`; every existing test of a surface Extrude unchanged; an Edge that is gone `Reference.Lost`.
- `pm-api`: the two new codes with their objects; an Extrude of an Edge built through the protocol.
- UI: the profile of a surface Extrude takes an Edge and a construction curve, that of a solid does not.
- Translator, on small old parts written in the tests: `curves` with an `edge` and with a `curve`, blind; `upToPoint` of a planar curve; `direction` along the base axis y with and without `flip`; `located.direction` against the side of the kernel, which sets `flip`; mixed `sketchCurve` and `edge`, a draft and an end the old feature trimmed unsupported.
- The part tests of the five files of the corpus are not run until the locator writes `located` (prerequisite 1); `fill-fillet-gap-195123` then compares F44 with its old sheet (3669.576 mm², rim 242.537 mm, [edit-curve.md](edit-curve.md)).

**Where the code does not offer what the sign-off assumed:**

1. **The side** (principle 3, deviation): the plane rule's normal outside a sketch is chosen by the order of the points and, for symmetric contours such as a circle, by rounding; it does not go along with the profile under a rigid motion.
2. **Joining** (principle 1): the chains of the state join everything in space; the Sweep's profile, which the sign-off names, joins Edges at Vertices and does not mix a sketch with Edges. The Extrude follows the Sweep, and a construction curve joins nothing; the old feature joined all its curves in space.
3. **Curves in no plane with a direction**: `extrude_curves` needs a given plane the curves lie in, and its checks keep every Face regular only for such curves (section 5 of sweep.md leaves them open for the Sweep). Principle 5 for curves read over the plane is new code in `pm-operations`, the largest part of this work.
4. **A contour that crosses itself** is not looked for by any extrusion of curves today; `first_meeting` does not find a single span that meets itself (the known gap of the planar surface, which the extension closes for it too). The Revolve and a Sweep along one segment do not ask either; that is not part of this.
5. **`resolve_profiles`** panics on a `Curve`; it takes regions, entities and Edges only.
6. **The translator** cannot know the old side without `located.direction`, a new entry for the locator (prerequisite 1).
7. **`Feature::reflect`** has no state today, and the references alone do not tell the entities of a spatial sketch from those of a planar one; it takes the state (principle 4).

**As built** (where the code deviates from the text above):

1. **The image** of a piece along d is `GeometricAlgorithmsCurve::image_along`, the one rule Project Curve uses as well (exact where the curve has an exact image, else the image of its fit with held ends), not `Curve::projected_along`. Curves on one line are `CurvesPlane::Straight` (the text called it `OnLine`).
2. **One way to sheets of curves:** `CurveSource::sheets` in `tool.rs` (the contours of a sketch, or Edges and construction curves) builds the sheets of the Extrude, the Revolve and the Sweep; `swept_sheets` went into it. A surface profile is resolved by `resolve_surface_profile` into `SurfaceProfile::Sketch` or `SurfaceProfile::Model`, for the Sweep and the Extrude alike.
3. **The meetings of principle 5 are asked of the loops of regions as well:** `sheet_arises_once` asks every contour carried out of its plane. The costs above, which name the loops of regions skipped, are higher by the O(n²) boxes of each loop.
4. **The joints of a construction curve** are corners of its contour and must lie within the linear resolution of each other (`ProfileError::GapAtCorner` of `OperationsWorld::curve_profile`, reported as `Operation.Profile.GapAtCorner` with the curve); a curve whose pieces meet only within a larger tolerance of their own fails.
5. **Copies.** A construction curve is no seed: a curve feature changes no body and fails a pattern or a mirror with `NotPatternable`, as a sketch does (`Feature::is_construction`, the one list of construction features; the Edit Curve was missing from the list of the seed rule and reached a bug), and a sheet of a curve of the model has nothing that moves (`NotPatternable`). The rule of the copies for a construction curve a seed feature made therefore has no case today; the copies are tested for the linear and the circular pattern and the mirror of three profiles of Edges (the loop of the upper Edges of a box without a direction and with the direction of an upright Edge, and one straight upper Edge with it), compared by area, vertices and box under the motion, not by the normals of the Faces. A direction along a base axis is not carried by a copy, as for every feature, so the copies take the direction of an upright Edge.
6. **The translation** maps `direction` of the kinds `axis` (the base axis, its sign positive), `sketchLine` (the entity, from its first point to its second) and `edge` (the Edge, its sign from `located.direction`); `std`, `feature` and `face`, which the table maps, are unsupported. An end at an object with a picked `direction` is unsupported: whether the old feature trimmed the sheet depends on the angle between the direction and the plane of the curves, which the translation does not compute. The trial Extrude that tells the kernel's direction carries the name the translated one takes and draws no number; where it finds no direction the Extrude is inserted with `flip` false and fails as the kernel fails it. The offset of a start is measured along the old axis without the old `flip`, as for a sketch.

### Revolve and Sweep: the profile at the axis

| Position | Solid | Surface |
|---|---|---|
| profile on both sides of the axis | `SweepError::CrossesAxis` | the same |
| edge on the axis | no side face, an edge between the caps | dropped; the contour falls apart there |
| vertex on the axis at the end of a contour or next to an edge on the axis | no side edge, a vertex (apex, pole) | the same |
| vertex on the axis between two edges next to the axis | valid, the caps close the body | `SweepError::TouchesAxis`: the sheet would touch itself in a point |

The most frequent case, the half profile of a region closed by a line on the axis, thus gives as a surface the surface of revolution without the line, e.g. a closed sphere from a semicircle.

### Sweep

| Case | Solid | Surface |
|---|---|---|
| tool runs through itself | union of the pieces of the path, with a warning | `ParameterError::SurfaceCrossesItself`: the union of two sheets does not exist |
| closed path, twist not a whole turn | union of the two halves | `SweepError::TwistDoesNotClose` |
| twist that maps the profile onto itself | band over several turns | the same, as long as the edges keep their direction; otherwise `TwistDoesNotClose` (a Möbius strip is not orientable) |

### Loft

The Loft visits sections in the order of their first selection. All sections must be open or all closed.

| Selection | Section | Result kinds |
| --- | --- | --- |
| Regions of one planar Sketch that form one profile | That profile, including holes | Solid or surface |
| One planar Face | Complete Face, including holes | Solid or surface |
| Curves of one Sketch, planar or 3D | One section per chain joined at shared points | Surface |
| Model Edges | One section per chain joined at Vertices | Surface |

How the choice in one Sketch gives its sections:

| Chosen in one Sketch | Sections |
| --- | --- |
| Regions that form one profile | One |
| Regions that form several profiles | None, `SectionNotConnected`: they lie in one plane, which no Loft leaves |
| Regions and curves | None, `SectionNotConnected` |
| One chain of curves | One |
| Several chains, all open or all closed | One each, in the order of the first reference of each chain |
| An open chain beside a closed one | None, `SectionsOpenAndClosed` |
| Curves that cross or touch without a common point | One each. Only shared points join curves. The Loft fails where it cannot run between them |
| More than two curves at one point | None, `SketchError::NotAChain` |

A connection names a point per section, on a curve of the chain of that section. A start on a point of a Sketch belongs to the first chain with a corner there. A failure names a section by its Sketch, or by its first chosen curve where the Sketch gives several. The names of Faces and Edges come from the curves and points of the chains. A curve belongs to one chain only, so two sections of one Sketch never share a name.

Selecting a planar Face keeps its inner Loops in the same section as its outer Loop. To follow only part of the boundary, select a chain of Edges for a surface. A curved Face has no section plane. A repeated Edge or Vertex in a Face boundary gives a branch, so it cannot bound a Loft cap.

Matching may split Edges. Each selected Face supplies a temporary sheet with its own topology, preserving the original orientation, parameter ranges, PCurves, names and tolerances. The copy drops smoothness and blend data from joins to neighbouring Faces. For n boundary cells the copy costs O(n log n) time and O(n) space. A start Vertex and explicit connector positions refer to the outside Loop in its traversal order, regardless of the order in which the Face stores its Loops. Caps inherit their source Face name, and the sides refer to the original Edges.

How far the move of a guide reaches, for the contour of a surface as for the outer loop of a solid, is in [loft-guides.md](loft-guides.md).

#### Matching a circle to corners

In a Loft between two closed sections, radial alignment assigns each corner its own position on an opposite circle. Each pair of Loops uses its own area centroids. This includes the Loops of holes. A long slot therefore keeps its short arcs together even if the circle centre is offset from the slot centre. The same matching supplies the preview, the connectors, and the final side Faces.

| Condition in order | Matching |
|---|---|
| A guide or an explicit start controls the matching, or radial alignment is off | Use the section matching with equal parameter intervals on a ring. Connections and guides take precedence over a start. |
| More than two contours in the chain, no whole circle, or fewer than two opposite corners | Use the general matching of the sections. |
| A manual connection cuts an Edge between existing corners | Keep the requested split and match the pieces between connections in order. |
| A corner has an unresolved direction, the angles overlap within their uncertainties or run out of order, or an arc would be below minimum size | Use equal parameter intervals for this ring, respecting all connections. |
| The corners have distinct directions that run once around the circle in reading order | Place the splits at those directions. A single pinned connector turns the whole set. Multiple pins scale the intervening angles separately on each arc between pins. |

Project the vector from the centroid to each corner into the circle plane. A projected length no greater than the sum of the two section tolerances leaves the direction unresolved. Otherwise the angular uncertainty is that sum divided by the projected length, floored at the angular resolution. Unroll the angles from the first ray, with the sign of the reading direction, and check every consecutive difference, including the return to the first ray. Scale each arc between pins by the ratio of its pinned angular span to its unpinned span. Each resulting arc must clear the minimum feature length with the combined tolerance. This takes linear time and linear temporary storage in the number of corners.

The corner of a radial connector stays at its Vertex. Drag the circular end to pin it. To split a straight or curved Edge between corners, turn off radial alignment and place a connection there. The Loft stores the alignment setting. It defaults to on for new Lofts and off when reading a file without the setting or importing a Loft with uniform ring spacing.

#### Section types

| Sections | Matching | Result |
|---|---|---|
| all closed (regions, or one closed chain each) | like the solid: via the centroids of the areas the contours enclose | the side faces of the solid without caps: one sheet for the outer contour, one per chain of holes |
| all open (one open chain each) | ends onto ends, in between like the arcs between two connections (`in_order`): equally many pieces in order, otherwise by the fraction of arc length | one sheet; the side edges at the ends are boundary edges |
| open and closed mixed | | `ParameterError::SectionsOpenAndClosed` |
| several profiles of the regions of one sketch, or regions and curves of one sketch | | `ParameterError::SectionNotConnected` |

#### Closed sections (built)

A section is what the regions chosen in one sketch form, one profile with its holes, or one closed chain of the curves chosen in it. The chain of a planar sketch is the loop of the region it encloses (counterclockwise, without holes); the loft reads it like that one. Therefore start, connections, guides and connectors address a closed contour unchanged: as the outer loop of the profile of the section.

| Cell | Name |
|---|---|
| side face | `Side(Entities…)` as for the solid: per section the entity of the piece, plus the pieces of the guides |
| copy of an edge of the first section | `StartEdge(Entity)`: boundary edge where the solid has its cap |
| copy of an edge of the last section | `EndEdge(Entity)` |
| side edges, vertices | implicit |

The operation is `loft_surface` (built as `loft_sheets`, merged with `loft_curves` into one entry once sections of edges came, see below): the loft of the solid without caps, then the splitting of the sheet into bodies by shells (`sheet_bodies`), because the chain of the outer contours and each chain of holes share no edge without caps. `LoftError::Reverses` is a failure of a solid alone: a cap lies in the plane of its section, so the side faces must leave that plane to one side. A sheet has no cap. Its side faces may leave a section to both sides of its plane, as a wall between two curves that bulges out past them does; what they must be is regular (`LoftError::Folds`) and free of crossings (`LoftError::CrossesItself`). Where they leave the first section to one side, the front lies as on the solid, away from the enclosed area; where they leave it to both, it lies as if they left it to the side the course of the loft goes to.

#### Open sections

**Principle:** an open chain is an arc between two connections that every section has by itself: its two ends. The loft matches them with the same rule as the arcs of a loop between two connections (`in_order`: equally many pieces in order, otherwise by the fraction of arc length); only the arc that closes the loop is missing. A chain of m pieces therefore has m + 1 side edges, the first and the last are boundary edges.

- **Centroid:** the centroid of the curve (weighted by length) instead of the area; it only orders and orients, as for the solid.
- **Which end is the start:** section 0 runs as its chain runs. Each further one runs in the admissible direction with the smallest cost. Admissible is a direction in which the points of the connections and guides lie in the same order along the chain as in section 0, the ends included: a point at the start stays at the start, one at the end at the end. The cost is the sum of the distances of corresponding ends to the section before (relative to the centroids, across the course). If no direction is admissible, the loft fails with `LoftError::ConnectionsCross`; if both are admissible and their costs are equal within the tolerance, with `LoftError::EndsAmbiguous`. So a connection or a guide through the ends resolves such an ambiguity.
- **Course:** as for the solid. Each section lies certainly beyond the minimum size in front of the plane of the section before (`TooShort`), and its plane does not contain the course (`SectionAlongLoft`). A loft between curves in one plane is thus not covered.

| Question | Rule | Follows from |
|---|---|---|
| front side of the sheet | to the right of the chain of section 0, seen from the normal of its plane | principle 1: the same rule as for Extrude, Revolve and Sweep of an open contour |
| start | without effect, as for a solid with connections: the chain starts at its end. It must be a corner point of its section, otherwise `StartNotOnSection` | the ends are connections |
| connection | points on the chain that cut it there; the arcs between ends and connections are matched individually | as for the solid |
| guide | meets each chain once; a guide through the ends of the sections guides the boundary edge | like a guide at a connection of the solid |
| connectors | one per side edge without a guide; the two boundary edges appear as fixed connectors without a handle: their points are the ends and cannot be moved | the preview shows the course of every side edge the loft builds |
| names of the boundary edges | `SideEdge(points…)` after the points of the sketch at the ends, one per section; where the joints of a guide split the boundary edge, plus the pieces of the guides as for the side face next to it | table of names in section 4 |
| open and closed mixed | `ParameterError::SectionsOpenAndClosed` | table above |

This is built in the matching and in the construction of the loft in `pm-operations`: a section is a sheet or a profile of curves (`CurveProfile`), a matched chain carries whether it is closed, and everything that counts around the loop (side edges, smooth transitions, the stretches of the guides between sharp side edges) counts from end to end for an open chain. The operation is `loft_surface` (built as `loft_curves`), the side edges for the connectors are delivered by `loft_rails` (built as `loft_curve_rails`); a section is a `LoftProfile`, a sheet or a profile of curves. In the feature, sections of open chains become `CurveProfile` instead of sheets.

A consequence of the rule for the start: two connections whose points lie on a section in reverse order do not cross but turn the section around; only from three connections on is there an order that admits no direction.

#### Edges as sections (signed off on 2026-11-29)

**Goal:** a surface loft takes as its sections not only curves of sketches but edges of bodies too, in a plane or not (bug report 2026-11-29-204710), e.g. to bridge the boundary edges of two sheets. Decided by the user on 2026-11-29: chains of edges that lie in no plane are sections too; a straight chain of edges takes the plane steepest to the course (D2 below).

**Principle 1, what a section is:** one chain of the chosen curves, as a guide already is: entities of one sketch joined at the points they share, or edges joined at their vertices (`World::edge_chains`, as for guides). Entities and edges, or edges of chains that only coincide in space, are not joined.

**Principle 2, how the loft reads a section: over its plane.** Every section has a plane: that of its sketch; for a chain of edges the plane it lies in, and where it lies in none, its best-fit plane (the least squares of its points by length; the plane it lies in where it does). Everything the loft takes of a section it takes of the chain projected onto that plane: the normal and with it the course and whether the section is read backwards (step 2 of the matching), the distance from the plane of the section before (`TooShort`), the area and centroid of a closed loop, the centroid of an open chain, the front side of an open sheet. The side faces run through the chain itself, not through its projection. For a section in a plane the projection is the identity: every loft of sketches stays as it is.

| Case | Plane | Result |
|---|---|---|
| regions, a closed chain of a planar sketch, or an open one that is the only chain chosen there | the plane of the sketch | as today |
| one of several open chains of a planar sketch | read from the chain, as for edges | straight chains loft into a planar sheet; bent ones lie in one plane: `LoftError::TooShort` |
| a chain of a 3D sketch, open or closed | read from the chain, as for edges | as a chain of edges |
| a chain of edges in a plane, open or closed | that plane | as a section of sketch curves: a closed chain is read as the loop of the area it bounds (its area and centroid those a planar sheet of it would have), an open one as a profile of curves |
| a chain of edges in no plane, open | its best-fit plane | a profile of curves, read over the plane |
| a chain of edges in no plane, closed | its best-fit plane | a closed profile of curves without a face, its loop area and centroid those of its projection; the sheet of the loft has no cap (a surface loft has none) |
| a straight chain of edges | the plane through the line whose normal is the course at the section (the direction between the centroids of its neighbours) without its part along the line: the plane the course leaves most steeply (D2) | as an open section; a course along the line: `LoftError::SectionAlongLoft` |
| a closed chain that encloses no area over its plane (it folds back onto itself, e.g. a bowtie, or is straight) | | `LoftError::SectionFolds` (new) naming the section: the loop has no side to run around the loft by |
| a closed chain whose projection crosses itself but encloses an area | its best-fit plane | read over the area it encloses; side faces that run through each other fail as every loft does (`LoftError::CrossesItself`) |
| several chains of edges or of one sketch, or edges and entities of a sketch | | each chain is a section of its own, in the order of its first reference (the sections follow the order of the choice, as sketches do) |
| a chain of edges that branches | | `ParameterError::SectionBranches` (new) with the edges at the vertex, as `GuidesBranch` names the curves of guides |
| edges for a solid loft | | not offered: as today, only regions make a solid |
| start | | a vertex at a corner of the chain (by identity, the vertex of one of its edges), besides a point of a sketch |
| connection | | a point on an edge at a fraction of its range, as on an entity |
| names | | `Side(…)`, `StartEdge(…)`, `EndEdge(…)`, `SideEdge(…)` after the names of the edges and vertices, as after the entities and points of a sketch |
| UI | | the profile field of a surface loft takes edges besides curves and regions; the start takes vertices |

**Layers:** the best-fit plane of points as `Scatter` in `pm-numerics`, the lowest crate that knows points and symmetric matrices (the scatter of weighted points; the meowNURBS solver dropped its private copy for it); the area and centroid of the projection of a loop onto a plane as `PlanarLoop::area_centroid` in `pm-geometric-algorithms`; in `pm-operations` a `CurveProfile` whose plane is given (a sketch) or read from its curves (`ProfilePlane::OfCurves`, `edge_profile`: copies of the edges of the chains, so that the loft splits the copies), and one entry `loft_surface` through `LoftProfile`s (sheets and profiles of curves, closed or open, mixed) in place of `loft_sheets` and `loft_curves`, `loft_rails` for all of them; the loft feature groups the profile into sections by principle 1 and builds the profile of each by principle 2, and addresses every section by its contour in space (start, connections, connectors); protocol and UI as in the table.

**How the plane of a section of edges is read** (`read_curves`, `courses` in `loft.rs`): points along every edge (16 parts each, by their middle and chord) give the best-fit plane; where all of them lie within the tolerance of the line of the largest spread, the chain is straight and the course decides its plane. A closed chain faces so that it runs counterclockwise about the normal, as the outer loop of a sheet (so does a closed chain of a sketch; its facing does not matter, the side faces face away from the area); an open one faces along the course, which says where the front of the sheet lies when it is the first section (to the right of the chain seen from that normal).

**Open, not part of this:** a loft through sections that are not chains of curves (faces); a cap on a closed non-planar section of a solid loft.

## Interfaces

| Layer | Change |
|---|---|
| `pm-geometry` | `CurveEval::length_moment`: length and first moment of an arc, for the centroid of an open section |
| `pm-operations` | `ProfileContour`, `CurveProfile`, `curve_profile`, `edge_profile`, `remove_curve_profile`; `extrude_curves`, `revolve_curves`, `sweep_curves` next to the three sweeps for faces, on the same `product`; `loft_surface` through `LoftProfile`s next to `loft`, `loft_rails` for both, on the same matching and construction; `SweepError::TouchesAxis`, `LoftError::EndsAmbiguous`; the splitting of a sheet into bodies by shells, shared with the Boolean |
| `pm-sketch` | `Sketch::contours`: the contours from regions and entities according to the table above |
| `pm-features` | `ProfileResult` in `tool.rs`; Extrude, Revolve, Sweep, Loft build according to `result`; order of the references: the profile, those of the feature, scope |
| `pm-protocol`, `pm-api` | `FeatureSpec`: `profile` instead of `regions`, `result` instead of `operation`; new error codes; the connectors of a loft report whether the outlines are closed (`closed`) and which connectors are fixed (`fixed`) |
| file | the variant `surface` of the operation; the field `regions` holds the profile and keeps its name. Without a new version, an older kernel rejects the unknown variant |
| UI | choice solid/surface on the four pages as a list with icon and text; as a surface the field of the profile takes regions and curves, the section of the result is dropped; fixed connectors of an open loft as a line without a handle; the tab "Surfaces" (see below) |

### The tab "Surfaces"

The command toolbar has a tab "Surfaces" next to "Features". **Rule:** the tab on which the user last worked (`featureTab`) says what a new feature builds: on "Features" solids, on "Surfaces" sheets. This also applies while another tab is in front (Sketch, Evaluate), and after a sketch the command toolbar returns to this tab.

The tab lists the commands of the features that work with sheets, plus Sketch and Plane, on which they build. Both tabs of features list the commands in groups, separated by a line: sketches (Sketch, 3D Sketch, Surface Sketch), reference geometry (Plane, Point, Helix), shapes (Extrude, Revolve, Sweep, Loft, Hole), boundaries (Planar Surface, meowNURBS), edges (Fillet, Chamfer), modify (Shell, Offset, Extend, Freeform, Rebuild Face, Edit Net, Trim, Knit, Unknit, Thicken), copies (Mirror, Linear Pattern, Circular Pattern, Transform) and combine (Boolean, Cut With Surface, Delete Face, Delete Body, Split Line). A tab shows the groups that have a feature on it; each feature module names its group, and the groups have one order for both tabs. Which these are, each feature module says itself (`FeatureModule.tabs`: the tabs that carry its commands; a feature that works only with sheets is only on "Surfaces"); it is checked against the kernel:

| Feature | On the tab | With sheets | New on the tab "Surfaces" |
|---|---|---|---|
| Sketch, Plane | yes | basis; a plane also lies on the planar face of a sheet | as on "Features" |
| Extrude, Revolve, Sweep, Loft | yes | build sheets | result "Surface"; the profile takes from the selection regions and curves that no other field takes (axis, path) |
| Mirror | yes | mirrors sheets, but does not unite them with their image (`NotSolid`) | without uniting |
| Boolean | yes | intersects a solid with a sheet, a sheet with a solid and a sheet with a sheet; no union with a sheet (`SheetOperands`) | subtract |
| Trim Surface | only there | trims sheets at bodies or a plane | |
| Mutual Trim | only there | sheets cut each other, pieces are dropped, the rest is joined | |
| Enclose | only there | makes solids of the regions sheets enclose, without trimming them | |
| Cut With Surface | yes | cuts solids at a sheet or a plane, of which one side remains | as on "Features" |
| Extend Surface | only there | pushes boundary edges of sheets outward along their surface | |
| Freeform, Rebuild Face, Edit Net | only there | rebuild faces of sheets and solids as B-spline nets and move their control points, the edges held to the faces beside them ([freeform.md](freeform.md)) | |
| Planar Surface | only there | builds a planar face from closed curves in a plane | |
| Knit | only there | sews sheets together at common boundary edges; closed, a solid results | |
| Unknit | only there | takes faces of solids and sheets off as sheets, or copies them; takes a body apart into its faces | |
| Offset Surface | only there | builds a sheet at a distance from faces | |
| Thicken | only there | makes a solid of the thickness from a sheet | |
| Delete Face, Delete Body | yes | remove faces and bodies of solids and sheets | as on "Features" |
| Pipe Cut | yes | removes from solids and sheets everything within a radius of chosen edges; the rest are sheets ([pipe-cut.md](pipe-cut.md)) | as on "Features" |
| Split Line | yes | splits Faces of sheets and solids along a Surface Sketch or along a line of constant u or v | as on "Features" |
| Fillet, Chamfer | no | the edge of a sheet is not manifold for the blend (`NotManifold`) | |
| Hole | no | the scope takes only solids (`NotSolid`) | |

**Preview:** a page opens in the display mode its module names for the parameters (`FeatureModule.defaultPreview`): "Ghost" for everything that changes bodies of the input, "Full" for parameters that build sheets, because sheets are new bodies and change none of the input. If a change of the parameters switches this mode (solid ↔ surface), the page takes it over; a mode chosen by the user stays as long as the change does not switch the default.

### Delete Face and Delete Body

Two features of their own, both on the tabs "Features" and "Surfaces". They build nothing new: every face, edge and vertex that remains keeps its name.

**Rule for Delete Face:** a body without one of its faces no longer encloses material. What remains of it are sheets, one per connected piece of its other faces.

| Body | Deleted faces | What remains |
|---|---|---|
| solid or sheet | some, the rest is connected | the body, as a sheet, under its name |
| solid or sheet | some, the rest falls apart into pieces without a common edge | the body and per further piece a new sheet of the same name; at the end of the feature they are distinguished |
| solid or sheet | all | nothing, the body is gone |

Edges that only the deleted faces used go along; edges between a deleted and a remaining face stay as boundary edges of the sheet, under the name they had. The operation is `delete_faces` in `pm-operations`; for this the topology changes the kind of a body (`BodyMut::set_kind`).

Pipe Cut also turns a solid into sheets: it removes everything of the faces within a radius of chosen edges, and the rest are sheets by the same rule ([pipe-cut.md](pipe-cut.md)).

**Delete Body** removes the selected bodies, solids or sheets, with everything that belongs to them. The other bodies stay as they are; a part may be left without a body.

Both pages open with the preview "Full": they only take away, a ghost over the input would have nothing to show. The option "Delete and Patch" closes the hole again with the faces around it; its rule and cases are in [delete-and-patch.md](delete-and-patch.md). Not built is "Delete and Fill" (a new face over the hole).

### Split Line

A feature that splits Faces along the curves of a sketch that lies on them. Nothing moves: the shape of the bodies stays, and a Face becomes several, each of which can be chosen on its own (to delete half of it, to draft or move it).

| Sketch | Faces it splits |
|---|---|
| a Surface Sketch, or a copy on Faces | its Faces, as its regions split them ([surface-sketch.md](surface-sketch.md), section 12) |
| a sketch in a plane | every planar Face of the bodies that lies in the plane of the sketch, whichever way it faces |
| a 3D sketch | none: refused as a reference of the wrong kind |

**Rule for a sketch in a plane:** a curve splits a Face where the Face has two different pieces on its two sides.

| Curve, on a Face in the plane of the sketch | What it splits |
|---|---|
| from Edge to Edge, or from an Edge to another curve that splits | the Face |
| longer than the Face | the Face; what lies beyond it splits nothing |
| closed, inside the Face | the Face, into what lies inside and what lies around it |
| with an end inside the Face that no other curve goes on from | nothing beyond its last meeting with a curve that splits; no slit is left |
| along an Edge | nothing: the Face ends there |
| across several Faces of the plane | each of them, and the Edge between them where the curve crosses it |
| construction geometry | nothing |

Where no curve splits a Face, and where no Face lies in the plane, the feature fails with `NothingSplit` naming the sketch. The new Edges are named after the curves lying on them; the pieces of the Faces, and of the Edges a curve ends on, are named as the pieces of every feature.

A sketch splits the Faces in its plane without the user choosing them: the plane says which they are, and a Face the user does not want split is kept by a curve that ends at its Edge.

Not built: a sketch projected along its normal onto Faces that do not lie in its plane, and a choice of Faces.

### Split Line along a line of the surface

Instead of the curves of a sketch, a Split Line can take one **line of the Surface** of one Face, on which a parameter is constant. Both answer the same question (where on its Faces is a Body split), give the same kind of result (new Edges in the role `SplitLine`) and differ only in where the curve comes from, so they are one feature with a choice "Split along", not two.

**Rule:** a line of constant u or v is given by a Face, the parameter held constant and its place, a share from 0 to 1 of the range of the Face in that parameter. The new Edges are the parts of that line inside the Face, and each is the parameter line of the Surface itself: a line, a circle, or the NURBS curve the control points give, with a straight line as its curve in the parameter plane. Nothing is fitted, so the two pieces lie on the unchanged Surface and meet exactly.

The share counts over the range of the **Face**, not of its Surface: on a trimmed Face 0 and 1 are where the Face begins and ends. A cut Face has pieces with ranges of their own, so a second cut counts over the piece it splits. The share is a number like any other: a variable can drive it.

| The line at the place | Result |
|---|---|
| crosses the Face from Edge to Edge | one Edge; the Face becomes two |
| crosses holes or notches | an Edge per stretch inside the Face, nothing across the holes; the Face falls into as many pieces as they separate |
| runs partly along an Edge of the Face, partly through its inside | Edges only inside |
| closes on a periodic Surface (a ring around a cylinder, a circle of a torus) and meets no Edge | a ring Edge without a Vertex; a cylinder falls into two bands, a torus stays one Face until the second ring |
| closes and meets the boundary in one place | one Edge from its Vertex around to it |
| runs open where the Face goes all the way around (a straight line of a whole cylinder) | one Edge, the Face stays one piece, cut open; a second one divides it. This is no failure: two cuts are two features, and the first would otherwise never be possible |
| runs into a pole inside the Face (the top of a sphere, the tip of a cone) | an Edge that ends in a Vertex at the pole; a second one ends at the same Vertex and divides the Face |
| is the pole itself (constant v at the top of a sphere) | `Operation.ParameterCut.AtPole` |
| runs along Edges only, or beside the Face (the share 0 or 1 of a Face with four sides along its lines) | `Parameter.LineCutsNothing` |
| ends within the tolerances of a Vertex | ends at that Vertex |
| ends beside a Vertex, neither on it nor apart from it | `Operation.ParameterCut.BelowMinimumSize` or `ToleranceExceeded`; a longer sliver is refused by the check of the result (`EdgeTooShort`) |
| a share outside [0, 1], from a variable | `Parameter.ShareOutOfRange` |

The operation is `cut_along_parameter` in `pm-operations`. Where a curve on a Face ends at the lanes of the Face is decided by one function for both ways of Split Line (`FaceAlgorithmsFaceRef::cuts`).

**Page:** the choice "Split along", the Face, the parameter the position counts along, and the position as a slider and as a percentage; the preview follows the slider. While a variable drives the position, the slider only shows it. A new Split Line takes a selected Surface Sketch, else a selected Face, else what the part has to offer.

### Trim Surface

A feature of its own, only on the tab "Surfaces". It builds nothing new: the pieces keep the names of their faces, and the tool stays as it is.

Where the tool would be the tube about edges of the sheet itself, Pipe Cut cuts by the distance from those edges instead ([pipe-cut.md](pipe-cut.md)).

**Rule:** a sheet has no interior; in its place stands the side behind it, away from which its normals point. With this, trimming is the Boolean the kernel already has: of the sheet remains what lies in front of the tool (`Subtract`), or what lies behind it (`Intersect`). No face of the tool goes into the result, because a sheet has no volume it could close.

| Tool | "In front of the tool" (`front`) | "Behind the tool" (`behind`) |
|---|---|---|
| sheet | the pieces on the side toward which its normals point | the pieces on the other side |
| plane (base plane, planar face, plane) | the pieces on the side of its normal | the pieces on the other side |
| solid | the pieces outside | the pieces inside |

The plane is not a case of its own: the feature trims with a planar sheet in it that reaches beyond the box of the target on each side by its diagonal.

What a tool does with the target follows from the same rule. A sheet has no material: a chain of cut edges that ends inside a face of the target, where the tool passes through the face and its rim lies beyond it, separates nothing there. Such a chain bounds no piece and leaves no edge; the side of a piece follows from the chains that bound it, those that run from boundary to boundary or close. A piece that only chains ending inside it reach has no side of the tool.

| Position of the tool relative to the target | Result |
|---|---|
| cuts it from boundary to boundary or in a closed curve | the pieces of the chosen side; if they lie apart, one sheet of the same name per piece |
| cuts it so, and also passes through a face of a piece along a chain that ends inside that face | the same pieces: the chain that ends inside the face separates nothing, and the face stays whole |
| ends in the target and bounds no piece there: its boundary lies in a face, the intersection chain ends there, and no chain from boundary to boundary bounds the piece it lies in | error `NotDividing`: that piece has no side |
| lies on the target and is smaller than it | error `NotDividing`: what would remain of the target lies in the surface of the tool beyond its boundary |
| does not meet the target, only touches its boundary or lies on the whole target | error `NothingTrimmed`: the sheet would stay whole or go whole |
| target is a solid | error `NotSheet` |

A piece of the target that lies on a sheet as tool counts as for every Boolean: behind the tool where both are oriented the same, in front where they face each other.

**In the kernel:** `boolean` admits a sheet as the tool of a sheet (before `SheetOperands`; the error stays for the union). A chain of cut edges that ends inside a face of the target is imprinted as a slit of that face: the selection reads no side at a slit, and the boolean removes it at the end with the slits of contacts; a region of the target that holds such a slit and no seam that decides it fails with `NotDividing`. A boundary "in the material" as for the solid does not exist. A sheet target's tool is not imprinted, so a cut edge has no counterpart on it; it keeps what it lies on there (a face of the tool or one of its edges), and the side of a piece follows from that geometry as at every seam. The pieces of the edges of the target that lie on a face of the tool are cut edges of the target too (the faces on either side of such an edge go to different sides of the tool), each keeping that face; a plane through the kink of a bent sheet divides it along the edge of the kink and creates no edge, so the feature takes a boundary that the sheet had no rim at, by the name of the edge, as the sign of a cut. The nearest point of the sheet decides only a region without a cut: beyond the rim of an open tool it says nothing about a side. `FaceAlgorithmsBodyRef::side` reports "no side" for a point in the surface of a sheet beyond its boundary, instead of treating it as a bug. The feature is `TrimSurfaceFeature` with `targets`, `tool` (`Bodies` or `Plane`) and `keep`; whether trimming happened it reads at a new edge among those the Boolean reports.

**Where the cut meets an Edge.** The Boolean first finds crossings on the boundary and passes their positions to the intersection of the two Surfaces. The search tolerance includes the largest Edge tolerance on either Face. A remote Edge can therefore let a search limit stand for a crossing farther away than the crossing and the intersection Curve jointly allow. The arrangement checks the end against the sum of those two local tolerances.

| End assigned to a boundary crossing | Parameter used on the Curve and both PCurves |
|---|---|
| Already within the local tolerance | Keep the parameter of the intersection. |
| Outside the local tolerance, with a foot inside it and only a short interval to discard | Trim to the foot of the crossing on the Curve. |
| No matching foot, or reaching the foot would remove a resolved interval | Keep the original range. A later visit of the Curve to the crossing cannot shorten the branch. |
| Trimming both ends leaves no resolvable range | Fail the intersection before creating an Edge. |

An interval is short when both its middle and its end lie within the search tolerance of its start. Each assigned end needs one Curve evaluation. Only a mismatch requires a projection and a check of the short interval.

**On the page** the tool has one field, whatever its kind. A base plane or a plane selected into this field is the tool: the choice "trim at" does not have to be switched beforehand, and the field stays active. A face stands for its body as long as trimming at bodies, and for its plane as soon as trimming at a plane; only for this the choice is needed. A plane can also be selected in the feature tree while a page is open, like a base plane.

The translation of the earlier application's mutual trim builds the result from other features (a copy, two trims at each other, Delete Body and Knit, [fwpart-compatibility.md](fwpart-compatibility.md)); in this application the feature is Mutual Trim.

### Mutual Trim

A feature of its own, only on the tab "Surfaces": sheets cut each other along their intersections all at once, a solid may cut them too, the user picks the pieces to drop or to keep, and what stays is joined where it meets.

**Rule:** all cuts are made first, on the sheets as they are; only then pieces are dropped. So no sheet has to be trimmed at one that is itself already cut back, and the order of the sheets does not matter for the shape. The operation is the arrangement of the Boolean with every sheet as a participant of its own, and the join is that of Knit: neither has a second implementation.

| Step | What |
|---|---|
| 1 Dividing | `divide_sheets`: the sheets imprinted with the intersections of each other and of the solid; a piece is what hangs together across Edges that are no cuts |
| 2 Choosing | the picks resolved to pieces; the picked ones go or stay, as the feature says |
| 3 Keeping | `keep_pieces`: the Faces of the other pieces go, the rest is turned to face one way and joined along the cuts, and cuts that divide nothing are removed |
| 4 Merging | Faces that lie side by side on one Surface across a cut become one |

| Position of the sheets | Pieces |
|---|---|
| a cut runs from boundary to boundary, or closes | two pieces |
| a cut ends inside a Face, because the other sheet ends there | it separates nothing there: one piece, and no Edge is left of it |
| no other body divides the sheet | one piece; it can be picked like the others |
| nothing is divided at all | `Parameter.NothingDivided` |
| two sheets lie on each other in part | the rim of the common part is the cut, where both have an Edge there; else `Operation.Knit.IntersectionFailed.Coincident` |

| The pieces that stay | Joined | Not joined |
|---|---|---|
| one of either sheet at a cut | one sheet with an Edge there | two sheets that touch |
| both of one sheet at a cut, none of the other | the sheet runs on; the cut leaves no Edge | alike |
| three or four at a cut | `Parameter.PiecesCrowded` with the Faces there: an Edge has two Faces at most | sheets that cross |
| pieces that meet nothing that stays | sheets of their own | alike |
| pieces that face against each other | the later ones are turned | as they were |
| none | `Parameter.NothingLeft` | alike |

With nothing picked every piece stays, and four meet at the cut of two sheets that cross. The page then says so and shows the pieces; it is the state in which the user starts to pick.

**The solid** only cuts. It stays in the part unchanged, and no piece of it goes into the result: a sheet closed by a solid's Face is the work of Cut With Surface or of [Enclose](#enclose).

**What a pick is.** A piece is named by its sheet and by the Faces that cut it from the rest, each with the side the piece lies on: "the piece of A in front of B". The name is that of the regions of a sketch, with Faces in place of the entities, and resolves by the same rules. So a pick holds while the sheets move, bend and grow, and changes only with the cuts:

| Since the pick | The pick |
|---|---|
| the sheets changed, the cuts are the same | the same piece |
| the piece was cut further, e.g. by a sheet that joined the list | all pieces it was cut into |
| the cut that made the piece is gone, so that it is part of a larger one | lost (`Reference.Lost`): the larger piece holds more than was picked. The page lists it, and the next pick or its button drops it |
| two pieces have the same Faces on the same sides, e.g. the crests of a wave above a plane | told apart by their places, as pieces of a split are |

**Names of the result:** the pieces keep the names of their Faces; a joined sheet has the name of the first of its sheets, in the order of their names. New Edges are named by the Faces that meet there.

**Page:** the surfaces, the cutting solid (optional), and the pieces, each with a box that is checked while it stays. In the 3D view every piece has a tag, "Keep" or "Drop", at a point inside it; a click on the tag or the box turns it over. "Later changes" says what happens to pieces that a later change of the sheets adds, and with it whether the picks name the pieces that go or those that stay; switching it keeps the choice. The preview shows the result over the sheets as they were.

### Enclose

A feature of its own, only on the tab "Surfaces": the regions of space that sheets enclose together are found and become solids, without the sheets being trimmed first. The faces of solids may close a region too. The user leaves out the regions that are not wanted.

**Rule:** every Face has two sides. Around an Edge the Faces that meet there divide the space into wedges, and the two sides that look into a wedge look into the same region; at the rim of a sheet, where a single Face ends, both of its sides do. The sides that hang together so are the boundary of one region. A Face with both sides in it does not bound the region, it only stands in it: a part that hangs over, or a fin. It is left out, and what is left is closed.

| Step | What |
|---|---|
| 1 Cutting | the sheets, and copies of the Faces of the solids, divided along all their intersections, as Mutual Trim divides sheets |
| 2 Regions | `enclosed_regions`: the sides joined around every Edge, per set the Faces with one side in it, copies of them joined as Knit joins sheets |
| 3 Cavities | a closed boundary that faces outward from another region is a cavity of the innermost region around it |
| 4 Choosing | the picks resolved to regions; the picked ones go or stay, as the feature says |
| 5 Merging | Faces that lie side by side on one Surface, where a sheet stood that was left out, become one |

| The sheets | Result |
|---|---|
| close, whether they hang over or not | a solid per region |
| a sheet runs all the way through a region | two solids that share a wall; each has a Face of its own there |
| a sheet ends inside a region | one solid; the sheet leaves nothing in it |
| a closed sheet lies inside a region and touches nothing | two solids, one of them with the cavity the other fills |
| a sheet that closes by itself | its inside |
| two regions touch along an Edge | two solids |
| a gap, or a sheet that ends before it meets the others | no region there; `Parameter.NothingEnclosed` where none is left. Gaps are not bridged: Extend Surface closes them, or Knit with a gap tolerance |
| three Faces or more meet at an Edge, and two of them are tangent there or lie on each other | `Operation.Knit.Tangent` with the Faces there: which lies beside which is not decided within the tolerances |
| one region touches itself along an Edge | `Operation.Knit.Pinched` with the Faces there: its solid would have no thickness |
| every region is left out | `Parameter.NothingLeft` |

**The solids** take part with the outside of their Faces and stay as they are; what lies inside one is no region. **The sheets** are used up, those that enclose nothing as well.

**What a pick is.** A region is named by the Faces around it, each with the side the region lies on, as a region of a sketch by its curves and a piece of Mutual Trim by the Faces that cut it. A pick resolves by the rules of the table there: it holds while the sheets move, takes all parts of a region that was divided since, and is lost where a wall is gone.

**Names of the result:** a solid has the name of its region. Its Faces keep the names of the Faces they come from, so that references to the sheets hold. A Face between two regions exists twice and has the side added to its name, whichever regions stay; a Face, Edge or Vertex taken from a solid is marked as the copy, since the solid keeps the original.

**Page:** the surfaces, the solids (optional), and the regions, each with a box that is checked while it becomes a solid. Tags, "Later changes" and the list of lost picks are those of Mutual Trim.

### Cut With Surface

A feature of its own, on the tabs "Features" and "Surfaces" in the group combine: solids of the part cut by a tool, a sheet or a plane, of which the part on one side of the tool remains. As with Trim Surface the side is chosen as the side that remains.

**Rule:** the same as for Trim Surface: a sheet has no interior, in its place stands the side behind it, away from which its normals point. Of every solid of the feature remains what lies in front of the tool (`Subtract`) or behind it (`Intersect`), closed by the pieces of the tool inside it: the boolean of a solid and a sheet the kernel already has. Each solid is cut by a copy of the tool, which the boolean uses up, so the tool stays as it is; a plane is the flat sheet in it that reaches beyond the box of the solid on each side by its diagonal, as for Trim Surface. The faces that close a solid are pieces of the faces of the tool and carry their names; at the end of the feature they are told apart from the faces of the tool, which stays.

| Tool | "In front of the tool" (`front`) remains | "Behind the tool" (`behind`) remains |
|---|---|---|
| sheet | the part on the side toward which its normals point | the part on the other side |
| plane (base plane, planar face, plane) | the part on the side of its normal | the part on the other side |
| solid | the part outside it | the part inside it |

What a tool does with a solid follows from the rule and the boolean:

| Position of the tool relative to the solid | Result |
|---|---|
| divides it: crosses it from boundary to boundary, or closes inside it | the part on the chosen side, closed by the pieces of the tool; if it falls apart, one solid of the same name per piece, told apart at the end of the feature |
| ends in the solid: its rim lies inside the material, or a chain of cut edges ends in a face | error `NotDividing`, from the boolean: the solid has no side there; unlike a sheet (Trim Surface), it has material on both sides of the rim, which no face of the tool closes |
| lies on faces of the solid up to an edge beyond which the solid goes on to the other side of it (a copy of the floor of a pocket, whose walls rise from it) | error `NotDividing`: no piece of the tool runs into the material there, so nothing closes the part on either side |
| does not meet the solid, or only touches it, so that its faces stay as they were or nothing remains | error `NothingTrimmed` with those solids: the solid would stay whole or go whole |
| a body to cut is a sheet | error `NotSolid`: sheets are trimmed with Trim Surface |
| a body is solid to cut and tool | error `BodyInBothRoles` |

Several tools act as the boolean takes them, one after the other: what remains lies on the chosen side of every tool. Two sheets whose fronts face each other keep the part between them with `front`; with fronts that face away from each other nothing lies in front of both (`NothingTrimmed`). Trim Surface takes several tools alike.

A cut shows in the faces of the result: a solid that is cut holds a face it did not have before (a piece of the tool that closes it, or a piece of one of its faces that the tool divided). A solid whose faces after the boolean are exactly those before stayed whole.

**In the kernel:** `CutWithSurfaceFeature` with `targets`, `tool` (`TrimTool`: `Bodies` or `Plane`) and `keep` (`TrimKeep`), regenerated by the same steps as Trim Surface (the tool resolved, per target a boolean with a copy of the tool or a sheet across the plane), which both features share; they differ in the kind of body they take and in how they tell that it was cut. The earlier application's Cut With Surface also took a sheet that does not divide the solid: it thickened the sheet far to the removed side and subtracted it. This kernel fails there (`NotDividing`).

**On the page** the solids to cut are picked by one of their faces; the tool has one field, as for Trim Surface (a sheet picked by a face, or a base plane or plane picked into it), and the choice of the side that remains.

**Not built:** the choice of individual pieces when a solid falls apart; whoever does not want a piece deletes it with Delete Body.

### Extend Surface

A feature of its own, only on the tab "Surfaces": it extends a sheet at boundary edges. Its shape says how the sheet runs on: on the surfaces of its faces (Same surface, the rule below, by a distance d), or by new faces beside the edges (Linear and Soft, [Shapes and ends](#shapes-and-ends)).

**Rule.** The selected Edge travels along its Surface. An adjacent Edge grows by its own definition wherever that definition continues. A free boundary with no data beyond its Vertex can be continued by a new Edge on the same Face.

1. **Each face grows on its own surface.** Each surface is defined on its whole natural domain (`domain`); no face arises.
2. **Keep the definition of every adjacent Curve.** Never evaluate fitted data outside their domain.
3. **Connect the two new Vertices by the moved Edge.** A Vertex retained at the start of a new path remains on the boundary.

Where an edge gets its further piece from:

| Curve of the edge | Its definition | Beyond its end |
|---|---|---|
| Line, circle or ellipse that reaches its new end on the incident Surfaces | The closed form | Grow the range |
| Shared line, circle or ellipse whose new end leaves a Surface | Intersection of the two Surfaces | Trace from the original Vertex and keep the original Edge |
| curve on a surface with a line or a circle in the parameter plane | itself | likewise |
| intersection curve of an edge between two faces | the intersection of their two surfaces | the intersection is traced further from the end of the data and joined to the curve (`FaceAlgorithmsEdgeRef::continuation`, `extended_beyond`), as the blend does at an edge |
| contact curve of a blend | the blend: support surfaces, radius, edge | the blend surface is extended to a larger window (`BlendSurface::extended`), and the contact curve gets the pieces over the new data, joined C2 to the existing ones |
| Free boundary whose Curve ends at the Vertex with `EndOfData` | The Curve ends there | Keep that Edge and continue its tangent and geodesic curvature on the Face with a separate Edge |
| Curve ending at a geometric limit or with only part of the required interval available | No continuation across that limit | Report `EdgeEnds` |

In this kernel the data of every non-analytic curve and surface are a fit of their definition over a window. "Grow according to its definition" therefore means: compute data from the same definition, never evaluate or extend the existing data beyond their end. The edge stays the same edge with its name; its data are afterwards those of the curve over the longer range, the new pieces joined C2 to the existing ones.

**Rule: first the surfaces grow, then the curves on them.** A curve on a surface exists only where the surface has data. If a growth needs a surface beyond the window of its data, first the surface is computed from its definition over a larger window, then the curve on it. This applies to every role in which a surface occurs:

| Role of the surface | What happens beyond its data |
|---|---|
| surface of a face that grows | the face gets the same surface with the larger window (`FaceMut::set_surface`); a blend surface computes for this the cross sections of the further chunks on its support surfaces (`BlendSurface::extended`) |
| blend surface on which a contact curve grows | likewise; the contact curve then lies on the surface with the larger window |
| support surface of a blend that is computed further | analytic surfaces are defined everywhere; a support surface whose own data end (a blend on a blend) ends the blend there: it is not enlarged along (see "Not built") |
| surface whose definition ends (pole, fold, no more cross section, boundary of the model space) | nothing: `SurfaceEnds` with this reason |

The window is enlarged until the data carry the growth or the definition ends (`Surface::with_more_data`, per step the next chunk at each end at which the data end before the definition); a chunk of a blend surface is twice as long as the one before it, so the number of steps is logarithmic in the distance. If an edge gets its curve on more of the surface of one of its faces than the face has data for, the face gets its surface with data over that curve (`Surface::with_data_over`, the range of u of the curve's box in the parameter plane): a face always holds the data its curves lie on. The curve may be the contact curve of a blend computed on the blend extended, or the continuation of an intersection traced on more of the data of a blend surface (`IntersectionContinuation`, which grows the data of its surfaces level by level as far as an answer needs). If the feature fails, the faces have the surfaces from before again.

**The contact curves of a blend are C2 quintics on the knots of the fit of the cross sections.** The fit of the cross sections is a quintic spline that carries the contact points on the support surfaces along; the contact curve on the support surface is this spline itself. On the blend the contact curve is (u, v(u)) with the place v of the contact point on the fitted circle; it is laid per span of the fit as a quintic through value, first and second derivative of v at the two ends of the span, and a span is halved where the quintic does not hit the contact point within the accuracy of the fit. Each piece thus depends only on the definition in its span, not on the range over which someone asks for the curve: over a larger window the curve has the same pieces and further ones, like the data of an intersection.

The new vertices follow per end from what connects there. None is searched: each is a length on a known curve or a local solution at the old vertex.

| What connects at the end of the selected edge | How it grows | New vertex |
|---|---|---|
| an edge in the interior of the sheet (between two faces) | by the length d along its curve, regardless of whether one of its faces grows or both | its new end |
| A free boundary at an angle, with a Curve reaching the distance | Along that Curve | Its new end |
| A free boundary at an angle, with data ending at the Vertex | Follow its terminal geodesic curvature on the Face | Intersection of that path with the moved Edge |
| a boundary edge, also selected, in the same face, at an angle | not at all; both travel | the point that has distance d from both (in the plane the mitre) |
| a boundary edge, also selected, connecting smoothly | not at all; both travel | the end of the geodesic from the old vertex perpendicular to the edge, length d |
| an edge, not selected, that connects smoothly | not at all: it cannot grow sideways | the end of this geodesic; it is a new edge, the old vertex stays |
| nothing: the edge is a ring | | none; the new ring is closed |

**A shared analytic Curve can leave its Surfaces.** Two fitted Surfaces can meet along a circle on their original trim and diverge from that circle outside it. Check the proposed endpoint on both Surfaces within the linear resolution required by the corner solve. If the stored PCurve no longer gives that point, try a fresh PCurve on the same Surface. Where that still misses, correct the original Vertex on both Surfaces in the plane normal to the tangent. The corrected point must be within linear resolution of the Vertex. A tangency or an ambiguous direction gives no continuation.

Order the two Surfaces so the normal cross product follows the increasing Curve parameter. Trace from the corrected point with unit initial speed, restore the original carrier order and solve for the requested arc length on that branch. The speed of a circle in its angle parameter depends on its radius, so the new interval has its own parameterization. Both Faces use the same result for a given end. Joining a previously grown rim can replace its Curve only when the new data cover the entire old interval. The endpoint check takes two Surface evaluations when the original PCurves suffice. A departure can require a PCurve fit and an intersection trace, stored once per end with space proportional to the guide nodes.

**The edge in the interior stays shared.** If both faces grow, its new piece is the edge between them. If only one grows, it is its boundary edge; if the other grows later, it is sewn to this piece as far as it reaches, instead of getting a second edge on the same curve. Whether two faces are extended in one feature or one after the other gives the same sewn sheet for the same distance.

**The distance from the selected edge** counts along the geodesics that leave it perpendicularly. Beyond an end of the edge it counts from the path that continues it there with its direction and its geodesic curvature: a straight line runs on straight, a circle as the same circle, and every other curve as the circle of the surface that fits its end. For the selected Edge this path defines the distance beyond its ends. The same construction on an unselected free boundary with exhausted data gives the new lateral Edge.

**The selected edge travels as a whole.** Its new curve runs between the places of the edge opposite which its two new vertices lie (the foot points), at the distance each has from it; in between the distance changes in proportion to the traversed length of the edge. At a boundary all distances are d, and the new curve is the offset of the edge by d, if needed beyond its ends. Only the new end of an edge in the interior has a different distance, because it grows by its own length: between it and the other end the new edge runs slightly oblique to the offset (for a straight line in the plane as a straight line). For a ring the new curve is closed.

**The angle at a continued side.** At a sharp corner the new end of a shared Edge can lie opposite a continuation of the selected Edge. Its tangent can turn enough that the new boundary would immediately cross the side. Measure the signed turn from the tangent pointing back along the side to the tangent pointing into the selected Edge, using the Surface normal. Resolve that turn over the length L of the continuation. At the new corner include the slope of the distance law in the boundary tangent.

| Geometry | Distance on this continuation |
|---|---|
| No continuation, no shared side, unresolved original angle or the same resolved turn sign | Keep the length law. |
| Reversed or unresolved new turn, old angle attainable | Restore the old angle at the new corner with the cubic below. |
| Restoring the angle would require travelling backwards or there is no regular tangent | Refuse the extension. |

Rotate the new side through the original signed turn. Resolve the resulting vector along the offset into the Edge (a) and across it in the direction of increasing signed distance (b). For spread J the required inward slope is J b/a. With s the length back from the new foot and q the difference from the current inward slope, add q s (1 − s/L)² to the distance on this continuation alone. This preserves both positions, the derivative at the original end and the entire interior distance law. At most one extra offset point is needed at each end. Fit and check the whole boundary as usual, including intersections away from the corner.

**Measuring the distance law.** When the two feet have different distances, accumulate lengths at span boundaries of the Curve between them, including the constant-speed continuations. A sample locates its span by binary search and measures only the remaining part of that span with the same length algorithm. For n spans and m samples this takes O(n) storage, O(m log n) searches and at most n + m span measurements. A constant offset needs no length table.

"Smooth" means: the tangents at the vertex deviate by less than shifts a point at distance d by the linear resolution.

**The tolerance of a new Vertex.** An Edge can lie beside its Face within its tolerance, for example a line along which a fill was fitted. It grows as that line, and the new Vertex is its end. The moved Edge ends up to one linear resolution beside that Point, the most the search for the corner accepts, plus the accuracy of its fit. The Lane of the growing Edge ends beside it by up to the tolerance of that Edge. Both can be more than the linear resolution. So the Vertex is measured once the new boundary stands, as the full check measures it, and takes the largest distance as its tolerance. The boundary is checked for crossings after that, because two Lanes that cross within the tolerance of their Vertex meet there. A Vertex that holds its ends stays as it is. A new part of an Edge takes what it deviates in the same way, at least the tolerance of the Edge.

At an old corner between two pieces of one line, the feature then merges the pieces into one Edge. This Edge takes the Lane of one piece, run on over the others, and the Lane can end farther from the new Vertex than the Lane of the last piece did. The merge gives the Vertex that distance too, up to the largest local tolerance. Beyond that it leaves the pieces apart.

Failure, always as an error of the feature, never as a half result:

| Situation | Error |
|---|---|
| the edge lies between two faces | `NotBoundary` |
| An Edge ends at a geometric limit or a proposed continuation would skip existing data | `EdgeEnds` with the Edge |
| a boundary edge does not reach the distance (it runs alongside the selected edge), or the new vertices of an edge overtake each other (the sides meet before the distance) | `SidesDoNotMeet` |
| A growing Edge leaves the Surface of its Face, on the way or at its new end, by more than the largest local tolerance | `SidesDoNotMeet` |
| The Surface ends before the distance, for example at a pole | `SurfaceEnds` with the domain limit |
| The Surface folds along the path or inside the proposed boundary | `SurfaceEnds` with `Folds`, shown as `SurfaceFolds` |
| the new edge crosses itself (the distance is larger than the radius of curvature of an edge hollow toward the outside), or the face would lie on itself (once around a periodic surface) | `CrossesItself` |

**Rule: the new boundary covers no place of the surface twice.** A face that grows stays one face: its boundary is afterwards the valid boundary of a piece of its surface. Otherwise the feature declines with `CrossesItself`. It is checked at four places, from early and cheap to complete; the first three are bounds that save work, the rule itself is the last:

| When | What holds | What it catches |
|---|---|---|
| at the corners, before every fit | the moved edge runs between its feet over at most one period of its curve, if it is closed | a neighbor that reaches the distance only after more than one turn around the closed curve: the moved edge would lie over itself |
| on the moved curve | the offset is regular at every sample point, the geodesics have not crossed | a distance beyond the radius of curvature of an edge hollow toward the outside |
| on the planned boundary | each loop goes around each periodic direction of the surface not at all or exactly once; a loop with sides is narrower than the period | a face that would lie on itself after one turn around a periodic surface |
| on the grown faces, before the result counts | the check that runs at the end of every feature, restricted to these faces (`AnalysisWorld::check_faces`): every curve on its surface, every vertex at the ends of its curves, the curves of every loop chained in the parameter plane, no loop on another | every boundary that the check at the end of the feature would have reported as an error of the kernel |

A valid boundary can enclose a fold. After checking each grown Face in ID order for boundary errors, check its interior for a reversal of the normal with `AnalysisWorld::fold_check_faces`. A reversal inside a regular boundary means the Surface itself limits the extension. Report it on the Face so the user can shorten the distance. The checks run in the same order for each Face, with the same subdivision cost as the fold check on that Face alone.

If any check fails, the World has the state from before the operation. Not checked is a boundary that crosses itself within one period without one of the four places seeing it: the check at the end of a feature does not intersect the curves of a boundary with each other.

**Intended:** if only one of the two faces at an edge in the interior grows, the edge here runs on by d. Only this way does extending one after the other give the same as extending in one go. And a free side here always grows until it has the distance d from the selected edge, even if an edge in the interior lies at the other end of the edge; there it grows in this case by d along itself.

At a fold, a geodesic may need ever smaller steps to satisfy its error estimate. An accepted step must reduce the stored remaining length. If the subtraction leaves the same value inside a smooth cell, the solver reports a singular path. A step ending on a kink may enter the next cell even when the change in length rounds away.

**Sampling a moved Edge.** On each refinement of its PCurve, collect the parameters of the new samples and the new error checks in parameter order. Compute the independent geodesics with the kernel worker pool. Collect the results in the same order, report the first failure in that order and reuse earlier samples by their exact subdivision keys. The least squares problem, measured deviations and knot refinement use the same code as for one point at a time. A round with m new places needs O(m) temporary result slots and O(n) space to enumerate the places of the current n spans. With one worker the computations run serially.

**Costs:** per end of a selected edge a length on a curve or a few Newton steps with one geodesic each; per selected edge a family of geodesics and a fit, computed once. A geodesic is integrated with step size control (one step where it is straight in the parameter plane; a few dozen over a blend surface). Analytic cases (straight line or circle in a plane, generator or circle of a cylinder) have the new edge in closed form and are optimizations, tested against the general case.

**Status:** all rows of the table "Where an edge gets its further piece from" are built.

- A line, circle or ellipse grows in closed form where it reaches the new endpoint on both Surfaces. If it leaves one, the new Edge follows their transverse intersection.
- An edge between two faces whose data stop before the new end grows according to its definition. The edge names it itself (`FaceAlgorithmsEdgeRef::continuation`), and the definition delivers the curve over the longer range (`Continuation::extended`):

  | Curve of the edge | Definition | How the data grow |
  |---|---|---|
  | data of an intersection (`Curve::Nurbs`) | the intersection of the surfaces of its two faces | the intersection is traced further from the end of the data and joined C2 to the data (`IntersectionContinuation`) |
  | contact curve of a blend (curve on the blend surface that lies at both ends of its data in the contact point with a support surface, the surface of the other face) | the blend | the blend surface is extended to the larger window; over the longer range the contact curve has the pieces it had and those over the new data, joined C2 (`ContactContinuation`) |

- For a continuation joined to the original data, the Edge, its new piece and a boundary that a previously extended Face already has there all get this one Curve (`EdgeMut::set_curve`): the pieces of a grown edge carry one curve and merge again into one edge. If an edge grows at both ends, it is extended at the second end from the curve it got at the first; all new boundaries are planned only when every growth is known.
- For an unselected free boundary, first intersect the original Curve with the moved Edge. If that requires data beyond the Vertex, use the same path of constant geodesic curvature that defines the extension of a selected Edge. Solve the corner with distance zero on the free side. The solution must continue outward from a data endpoint. A geometric limit, including a fold or pole, stops growth. The fit covers only the new interval and runs from the old Vertex to the intersection in either parameter direction. This costs a second corner solve and one PCurve fit per such end, with storage proportional to its spans. On a plane the continuation is the osculating circle, or a straight line at zero curvature.

**The data of a contact curve end where its fit ends.** The fits of the contact curves (on the blend and on the support surface) are bounded with `EndOfData`, like the data of an intersection: beyond that the curve exists only from its definition. So every question that follows a curve beyond its end needs the definition instead of the data:

| Question | Where | Beyond the end of the data |
|---|---|---|
| an edge grows (Extend Surface, the blend beyond a vertex) | `FaceAlgorithmsEdgeRef::extended_beyond` | `Continuation::extended` |
| the kind of contact of a curve with a surface at a point (piercing or touching) | `intersect_surface_knowing`, for an edge `FaceAlgorithmsEdgeRef::intersect_surface` | the curve is traced piece by piece along its continuation (`Continuation::beyond`) until it has left the surface |
| the kind of contact of two curves at a point | `intersect_curve_knowing`, for edges `intersect_edge` and the crossings with the lanes of a face | likewise, for each of the two curves |

Without a continuation a curve ends with its data, and the convention applies as before (piercing or crossing). The continuation is asked only when a contact is traced beyond an end of the data; this also hits edges on intersection curves whose contact at an end of their data was previously decided by the convention. A pocket whose corner lies in the vertex at the end of a contact curve (`bugs/pocket-in-a-side-face-up-to-the-end-of-the-round-along-a-spilled-foot-round`) depends on both contact questions: the contact curve touches the wall of the pocket there and one of its edges.

Limits: the intersection pieces of a running Boolean and the curves of a blend sheet that are not yet edges are traced only as far as their data reach (their caller names no continuation). The crossings of a curve with the lanes of a face know only the continuation of the lanes, not that of the curve.

The reports at which earlier versions failed are regression tests under `kernel/parts/bugs/`: `report-184355` (the intersection edge across a blend travels back into the cutout, the neighbor runs away at one end), `report-184456` (a ring without a closed form; the area grows by length times distance, 47.650255 · 5), `report-192932` (two faces and then the blend between them, extended one after the other: sewn, 29 instead of 35 edges, 24 / 250 / 67 ms instead of 18 / 5,664 / 1,536 ms), `report-202331` (boundaries next to faces that are already extended further: each face is sewn to the boundary the neighbor has there) and `report-202455` (the boundary next to an intersection curve whose data end at the boundary: the edge grows along the further traced intersection). The areas of the last two are recomputed by hand feature by feature (half disc whose diameter travels between two growing circular arcs: h · R · cos(d / R) + R · d with h = R · sin(d / R)). In addition a test extends every boundary edge of every sheet of all part tests individually by 1 and by 5 as a feature: every extension passes the check at the end of the feature or is cleanly declined. In the three reports with the fillet between cylinder and torus (`192932`, `202331`, `202455`) the contact curves grow at both ends beyond their fit on the first extension; since they follow the blend there instead of the continuation of the fit, the areas are smaller by 0.0033 mm² (32,941.0743 instead of 32,941.0776 in the first), the topology is the same.

**Interfaces:** `Surface::path` (a path of constant geodesic curvature with its fanning, the geodesic as a special case), `Offsets` (the points and curves at a distance from a curve on a surface, between two foot points). `OperationsWorld::extend_edges(edges, distance)` plans all new boundaries before it changes the World. The table of the new vertices at the ends of a moved edge is one crate-private function (`moved_end` in the module `extend`) with a signed distance, which the band of a Lip or a Groove uses as well, inward by its width ([lip.md](lip.md)). On a closed curve of an edge that is not chosen (a circle), the new vertex is the point on the edge or on the rest of the turn the edge leaves free beyond its vertex, whichever holds it: the edge shrinks at a reflex corner and grows at a convex one (test `an_arc_at_a_reflex_corner_shrinks_to_the_moved_edge`). The feature `ExtendSurfaceFeature` (token `ExtendSurface`) holds the references to the edges, the shape and the end ([Shapes and ends](#shapes-and-ends)); in the protocol `FeatureSpec::ExtendSurface { edges, shape, end }`, in the file `extendSurface`. The errors of the operation come as `Operation.Extend.*` with the edge or the face as object, a distance ≤ 0 as `Parameter.LengthNotPositive`. The page is only on the tab "Surfaces": a field for the edges, the extension type, the end condition and the distance or the plane; the preview lies as a ghost over the input.

#### Shapes and ends

**The shape** says how the sheet runs on beyond a chosen edge, **the end** how far.

| Shape | What the extension is | How it meets the face at the edge |
|---|---|---|
| Same surface | the face itself, grown on its surface (the rule above) | it is the face |
| Linear | a new face beside the edge, ruled: straight on along the tangent of the face across the edge | tangent (G1) |
| Soft | a new face beside the edge, whose sections across the edge leave it with the curvature of the face across the edge and run out straight | curvature continuous (G2) |

| End | How far |
|---|---|
| Distance | the distance d, along the surface for Same surface, along each section for Linear and Soft |
| Up to surface | for Linear and Soft: each section as far as its end reaches the target, a base plane, a construction plane or a planar face, taken as its whole plane |

**Rule of Linear and Soft: the chosen edge stays where it is and becomes the edge between its face and a new face beside it, swept by the section of the shape along the edge.** Nothing of the sheet moves: the face keeps its surface and its boundary, and the extension is a face of its own on a surface of its own.

At every point P of the edge the face gives a frame: `out`, the unit vector in the tangent plane of the face perpendicular to the edge, pointing away from the face; `n`, the normal of the face; and κ, the normal curvature of the face along `out`, positive where the face bends towards n. The section at P lies in the plane of `out` and n, and has the length L along it:

| Shape | The section at P, s from 0 to 1 |
|---|---|
| Linear | the line P + s · L · out |
| Soft | the cubic Bézier with the control points P, P + a · out, P + 2a · out + h · n, P + 3a · out + 2h · n, h = 3/2 · κ · a², its leg a such that its arc length is L |

The soft section leaves P along `out` with the curvature κ: its second derivative at P is 6h · n, so its curvature there is 2h / (3a²) = κ, and since it shares the tangent plane and the edge with the face, the two agree to second order across the edge. Its last three control points lie on one line, so it ends straight; it turns from `out` by less than a right angle however curved the face is. Its length grows with a, from 0 without bound, so every length has its leg.

The new face lies on the surface S(t, s) of the sections at the points of parameter t of the edge, a NURBS surface fitted to them (`NurbsSurface::fit`, within the accuracy of a fit), closed in t where the curve of the edge repeats over its range (a ring, or an edge closed at its vertex as smoothly as its curve runs on). Its boundary: the chosen edge (s = 0), the far edge (s = 1, the ends of the sections), and for an edge with two ends the sections at its ends (t at the ends of the edge). It faces as the face does at the edge, so the sheet stays oriented.

**The length of the sections.** With Distance every section has the length d. Up to surface, the end of the section moves on a known curve as its length grows: along `out` for Linear, on the parabola P + 3a · out + 3κa² · n for Soft. Each section ends where that curve first reaches the plane of the target ahead of the edge: for Linear at the length of the crossing of the line with the plane, for Soft at the length of the section of the leg of the first crossing of the parabola, a root of a quadratic. A target that a section cannot reach ahead of the edge (the line parallel to the plane or leading away from it, the parabola turning away before it, the edge on the plane) fails.

What meets a chosen edge at its ends (Linear and Soft):

| At an end of the chosen edge | The side of the new face there |
|---|---|
| nothing: the curve of the edge repeats over its range | none: the new face is a band around |
| the edge itself, closed at a vertex where its curve does not repeat (a corner of the curve) | not built (`CornerNotBuilt`) |
| another chosen edge whose section there is the same: the two edges meet tangentially, their faces agree there to the order of the shape (the tangent plane for Linear, also the curvature across for Soft) and the sections have the same length | one edge, the side of both new faces |
| another chosen edge whose section there is not the same within the tolerance of the vertex (a corner, or faces that meet with another curvature), or two or more other chosen edges | not built: the corner between new faces would need a face of its own or a mitre (`CornerNotBuilt`) |
| anything else: a boundary edge not chosen, an edge between two faces of the sheet | a boundary edge of the sheet: the section at the end |

Failure (Linear and Soft), always as an error of the feature:

| Situation | Error |
|---|---|
| the edge lies between two faces | `NotBoundary` |
| the face has no tangent plane at a point of the edge (a pole) | `SurfaceEnds` with the reason `Pole` |
| a section does not reach the target ahead of the edge | `TargetNotReached` with the edge |
| chosen edges meet at a vertex where their sections differ, or more than two of them | `CornerNotBuilt` with the vertex |
| the surface of the sections cannot be fitted | `NotConverged` with the face |
| the new face is no valid face (it runs through itself: a section longer than the radius of an edge hollow towards the outside) | `CrossesItself` with the face |
| the shape Same surface with the end up to surface | `Parameter.EndNotForShape` (not built) |

**Costs:** per chosen edge the fit of one surface: per sample of the fit the frame of the face at a point of the edge (the derivatives of its surface up to the second order) and, for Soft by a distance, the leg of the length (a few lengths of a cubic); per end of the edge a comparison of two sections. Nothing is searched over the sheet.

**In the kernel:** `OperationsWorld::extend_beside(edges, shape, length, name)` (module `extend_beside`) plans the surface of every chosen edge and the shared sides before it changes the World, builds the new faces into the shell of the face of each edge, and checks them (`AnalysisWorld::check_faces`); after an error the World is what it was. The feature holds the shape (`ExtendShape::{SameSurface, Linear, Soft}`) and the end (`ExtendEnd::Distance(d)` or `ExtendEnd::UpToSurface(PlaneChoice)`); in the protocol `FeatureSpec::ExtendSurface { edges, shape, end }`, in the file `extendSurface` with `shape` (not written for Same surface, which a file without it means) and `distance` or `upTo`. The new faces are named `Side(edge)` after the edge they lie beside; their edges and vertices get their names at the end of the feature. The errors `Operation.Extend.TargetNotReached` (with the edge) and `Operation.Extend.CornerNotBuilt` (with the vertex), and `Parameter.EndNotForShape`. The page offers the extension type, and the end condition up to a surface only with Linear and Soft, with a field for the plane.

**Not built:** the shape Reflective of the earlier application, the end up to a point, up to a curved surface (the target must be planar; a curved face fails with `NotPlanarFace`), up to surface with Same surface, and the corner between two new faces at an angle.

**Not built (Same surface):** the ends "up to point" and "up to surface", shortening (negative distance), taking along tangentially connecting edges (propagate), a dimension for dragging in the 3D view. A boundary edge from an intersection does not remember the surface that cut it; until it does, it has no definition beyond its end on a curved surface (`EdgeEnds`). Limits in growing a blend:

- A support surface whose own data end (a blend that lies on another blend) is not enlarged along: the blend ends where its data end.
- If the filleted edge runs on a closed curve (e.g. the intersection of two cylinders), the blend grows only until it reaches its own other end (`Loop`).
- An edge that grows beyond the end of its data asks its definition for one and a half times the stretch it needs at the speed of its end. If the definition ends before this reach but after the target, the feature fails with `EdgeEnds`, although the curve would have sufficed.
- The contact curve on the blend is a quintic per span only where the fit of the cross sections carries the contact points along accurately enough and the support surface is a surface. Otherwise (support surface is a curve, or the carried points do not suffice) both contact curves are cubic fits through the exact contact points as before and are refitted over the whole range when growing.
- The surface is enlarged at both ends at which its data end, even if the face grows at only one.

### Planar Surface

A feature of its own, only on the tab "Surfaces": from curves that lie in a plane and close up, a planar face is made.

**Rule:** what is selected is the boundary, not the area. The selected curves are connected into chains at common end points, regardless of where they come from; each closed chain is a loop. All loops lie in one plane. A loop that lies in no other is the outer contour of a face; the loops directly inside it are its holes; a loop in a hole is an outer contour again. Each face is a sheet of its own.

What can be selected:

| Selected | Contributes to the boundary |
|---|---|
| region of a sketch | its loops (outer contour and holes), as in the profile of a surface |
| curve of a sketch (entity) | the whole entity |
| piece of a curve of a sketch, between two neighbouring points where other curves or point entities of the sketch, ends of curves of other sketches or Vertices cut it | the curve over the range of the piece |
| edge of a body (solid or sheet) | the curve of the edge between its vertices |
| piece of an edge, between two neighbouring points that sketches put on it or Vertices of other Bodies on it, or such a point and a vertex | the curve of the edge over the range of the piece |

What the pieces are is decided as for meowNURBS ([boundary-pieces.md](boundary-pieces.md)): where the curve or the edge under the pointer is cut, the piece is picked, elsewhere the whole. A reference to a whole curve or edge stays one, also where it is cut later.

Curves from sketch and body may be mixed: a chain may consist of edges of a body and a line of a sketch that closes it, also a line drawn across a face with the pieces of the edges it ends on. An open sketch alone closes nothing; it counts only together with the edges that close it.

| Situation | Result |
|---|---|
| one closed chain in a plane | one face, one sheet |
| closed chains inside each other | the outer one with those directly inside it as holes; a chain in a hole is a further face |
| closed chains next to each other | one face per chain, one sheet of the same name per face |
| a chain stays open (an end without connection) | error `NotClosed` with the open end, the piece nearest to it and the distance, as for meowNURBS ([meownurbs.md](meownurbs.md)) |
| three curves at one point | error `NotAChain`, as for `Sketch::paths` |
| two curves cross or touch or lie on each other, elsewhere than at a common end | error `Crosses` with both; whoever wants the pieces up to the intersection points selects the pieces, or the regions of the sketch |
| a chain encloses no area | error `NoArea` |
| the curves do not lie in one plane | error `NotPlanar` with the first curve beside the plane |
| all curves lie on a straight line, and no selected sketch gives the plane | error `NoPlane`: they do not determine a plane |

**The plane** is the one through the selected curves: its origin in the first point of the first curve, its x axis toward the farthest point of the curves, its normal such that the point that lies farthest beside this line lies on the side of the y axis. If all curves lie in the plane of a selected sketch, it is exactly this one, with several that of the first selected. A sketch alone does not determine the plane: a line lies in many planes, and the chord of an arc closes it in the plane of the arc, regardless of the plane on which its sketch lies. Each curve must lie in the plane within its tolerance (the tolerance of its edge, the linear resolution for the curve of a sketch).

**The ends:** two ends are a corner if they lie within the sum of the tolerances of their curves, at most the largest tolerance a vertex can hold. The vertex gets the distance of the two ends as tolerance.

**The orientation** is told by whoever knows the plane of the face with one side: a sketch in it, otherwise a face at it, otherwise only the curves themselves.

| Selected | Plane | The face points |
|---|---|---|
| all curves lie in the plane of a selected sketch, also together with edges | that of the sketch | along its normal |
| only edges and pieces of edges | through the curves | such that its loop runs against the lane of the first selected edge, or of the edge the first selected piece belongs to: the new face continues the body there with the same orientation, like a lid |
| edges and curves of sketches that do not lie in the plane of any of the sketches, e.g. an arc and its chord from a sketch on another plane | through the curves | as with edges alone: against the lane of the first selected edge |
| only curves of sketches that do not lie in the plane of any of the sketches, e.g. lines from sketches of two planes | through the curves | along the normal of the plane through the curves |

**The result** is always a new body. The face is not sewn to the bodies whose edges were selected; that is Knit.

**Names:** the body `Body()`, the face `Face(sources of the outer contour)`, each edge `Copy(source)` after the entity of the sketch or the edge of the body it comes from; the vertices are implicit. The edge does not carry the name of the source itself: otherwise two living edges would have the same name.

**In the kernel:** `OperationsWorld::planar_faces(side, loops, curves, name)` gets the loops of the regions (`Sketch::profiles`, already closed, with their corners) and the loose curves, and decides everything before it changes the World: the plane (the first of the planes of the sketches in which all curves lie, otherwise the one through the curves), the chains, the crossings (each pair of curves whose boxes meet, intersected once), the running direction of each loop by the sign of its area and the nesting with rays from points of the inner loop. The last two are geometry of a plane and are in `pm-geometric-algorithms` (`PlanarLoop::signed_area`, `winding`, `probes`); the regions of the sketch take the same functions instead of their own. A curve that provably lies in the plane (`in_plane`) gets its exact curve there, every other one a fit whose deviation goes into the tolerance of the edge. The steps are also the order of the errors: a curve that lies beside the plane at its sample points fails with `NotPlanar` before chains and areas are checked; a loop without area (`NoArea`) is then one that encloses none in its plane.

**Status:** built. The feature `PlanarSurfaceFeature` (token `PlanarSurface`) holds the references of the boundary in the order of selection; in the protocol `FeatureSpec::PlanarSurface { boundary }`, in the file `planarSurface`. It consumes the sketches of its regions and curves. The errors of the operation come as `Operation.Planar.*` with the sources as objects. The page is only on the tab "Surfaces" and has one field for the boundary (regions, curves of sketches, edges, pieces of either, construction curves); the preview is "Full", because a new body arises. Part tests under `kernel/parts/planar/`: the region of a rectangle, the lid on the rim of four walls, the plate with a hole from curves, the line of a sketch together with three edges; under `kernel/parts/bugs/` the arc at the end of a sweep with its chord from a sketch on another plane.

**Not built:** a single curve that crosses itself is not recognized: each curve is intersected only with the others.

**Intended:** edges and curves of a sketch may close a chain together.

### Knit

A feature of its own, only on the tab "Surfaces": sheets are sewn into one sheet along their common boundary edges; if the result is closed, it can become a solid.

**Rule:** Knit sews what lies on each other. No face arises: two boundary edges on the same curve become one edge with two faces. Two faces that then lie side by side on one surface across a sewn edge become one face named after both, and two edges left alone on one curve at a vertex between them become one edge, as after a union (`OperationsWorld::merge_faces_along` along the sewn edges): a face of the kernel never borders a face on its own surface. The result is one body: each selected sheet is afterwards connected with the others. A shell without a boundary edge encloses a volume and can become a solid; its normals then point outward.

| Position of two boundary edges | Result |
|---|---|
| the same curve over the same length, within the sum of their tolerances | one edge; their vertices coincide |
| the same curve, but one ends in the middle of the other | both are split at the vertices of the other; the common piece becomes one edge, the rest stays boundary |
| they touch only in a point | nothing is connected there: vertices coincide only at the ends of a sewn edge |
| three or more boundary edges on one curve | error `NonManifold`: an edge has at most two faces |
| further apart than the tolerance | they stay boundary |

| Position of the sheets | Result |
|---|---|
| all are connected via common boundary edges | one sheet: the body of the first selected, with its name; the others merge into it |
| two faces side by side on one surface across a sewn edge (two halves of a planar face, one mirrored) | one face, named after both |
| one shares a boundary edge with no other | error `Apart` with this sheet; nothing is sewn |
| one crosses another in the interior of a face, or a boundary ends in the interior of a face | error `Crosses`: that is Trim, not Knit |
| the faces at a sewn edge are oriented oppositely | the sheet selected later is turned around, the first keeps its side; if the shell cannot be oriented consistently (a Möbius strip), error `NotOrientable` |
| the result is closed, a solid is requested | a solid; the normals point outward |
| the result still has a boundary, a solid is requested | error `NotClosed` with the boundary edges |
| a single sheet that is already closed, a solid is requested | a solid |

**The result** is chosen by the user: `Sheet` (only sew) or `Solid` (sew and close). `Solid` fails instead of silently delivering a sheet.

**The tolerance** is the sum of the tolerances of the two edges, as everywhere in the kernel. What this kernel builds itself (Planar Surface at the edges of a body, Trim, Extend) lies on each other by construction.

**The tolerance of a knit (gap control).** A knit may be given a tolerance of its own, for sheets whose boundaries were built apart by more than their own tolerances (curves of a sketch drawn onto edges, imported geometry). **Rule: what lies within the tolerance of the knit counts as lying on each other.** Every boundary edge of the sheets, and every vertex on one, takes part with at least half the tolerance, so that two of them within the tolerance of each other meet by the sum of their tolerances, as everywhere in the kernel; the edges joined across a gap carry the gap as their tolerance afterwards, and every other edge and vertex the tolerance it had, or the one its geometry needs where that is more. A boundary edge no longer than the tolerance is no edge at it: it lies within the tolerance of a point, and it collapses into one vertex before the sheets are sewn (the sliver a fill leaves where it closes a gap between two ends of its boundary).

| Two boundary objects of different sheets | Without a tolerance of its own | With the tolerance t |
|---|---|---|
| within the sum of their own tolerances | on each other | on each other |
| farther apart than that, within t | apart: they stay boundary | on each other: joined, the gap their tolerance |
| farther apart than t | apart | apart |

| A boundary edge of one sheet | Without | With t |
|---|---|---|
| longer than t | an edge | an edge |
| no longer than t (its ends within t of each other) | an edge | collapsed into one vertex, the loop of its face closes through it |

The tolerance is at most the bound of a stored tolerance (10⁻³ mm): a gap wider than that is a gap of the model, not one of computation, and no edge of the kernel holds it (`Parameter.ToleranceAboveBound`).

**In the kernel (tolerance):** `OperationsWorld::knit(sheets, solid, tolerance)` collapses the short boundary edges (`World::collapse_edge`, the start vertex keeping the points of both) and raises the tolerances of the boundary edges and of their vertices to half the tolerance before step 1, and after step 8 sets every edge and vertex it raised, and every piece of such an edge, to what it had (a piece: the floor of the tolerances) or to what its geometry deviates (`AnalysisEdgeRef::deviation`, `AnalysisVertexRef::deviation`), whichever is more (module `knit_gap`). The feature holds the tolerance as an option (`KnitFeature::with_tolerance`), a number that expressions can drive (`FeatureParameter::Tolerance`); it checks it before it resolves (`Parameter.LengthNotPositive`, `Parameter.ToleranceAboveBound`). The page has the check box "Gap control" and the field of the tolerance, which starts at half the bound.

**In the kernel:** `OperationsWorld::knit(sheets, solid)` runs on the arrangement (`arrangement`) that the Boolean also takes: its table of the pairs of objects of two participants, the stamping that splits edges at the vertices of the others and names the pairs of counterparts, and the joining of the pairs (`join`). Each sheet is a participant; between stamping and joining there is no selection, because every face stays; the feature merges the faces across the sewn edges afterwards, as the union of solids does. The Boolean still does not admit the union with a sheet (`SheetOperands`): sewing is not a Boolean, because nothing is classified and nothing discarded.

| Step | What |
|---|---|
| 1 meeting | the table of the arrangement, one participant per sheet |
| 2 crossing | nothing meets in the interior of a face: no intersection curve, no boundary edge in a face, no faces on each other, no touch (`Crosses`) |
| 3 connection | each sheet shares an edge with the others, directly or via others (`Apart`) |
| 4 splitting | edges split at the vertices of the others, the pairs of counterparts |
| 5 turning | no curve carries more than two edges (`NonManifold`); sheets turned so that the lanes of each pair run against each other, starting from the first sheet (`NotOrientable`) |
| 6 joining | the pairs joined; the edge of the sheet selected earlier stays, with its name |
| 7 one body | all faces in the body of the first sheet, the other bodies removed |
| 8 one solid | where requested: no boundary edge remains (`NotClosed`), the normals point outward |

Up to step 3 the World stays unchanged; from step 4 it is changed, and an error leaves it to the feature, which then discards its state. In addition there are the errors of the arrangement with the same codes as for the Boolean: `IntersectionFailed`, `ToleranceExceeded`, `BelowMinimumSize`, `SeamedRing`.

**The groups of sheets that knit:** `OperationsWorld::knit_survey(sheets, tolerance)` answers, without changing the World, which sheets hang together through common boundary edges, directly or via others, and which pairs of faces of different sheets meet in the interior of one, each pair once, the first the one the knit refuses: steps 1 to 3 of the table without the refusals of `Crosses` and `Apart`, the groups in the order of their first sheets, each in the order given; with a tolerance, on a copy of the World loosened as the knit loosens it. Each group with more than one sheet passes step 3 by itself. The feature stays all or nothing; the query is for a caller that knits each group by itself, the translation of old files (the old knit kept a sheet that met none as a further shell of its one sheet). Its errors are those of the arrangement in step 1.

A correction to the arrangement came along in building: in stamping, each participant got a vertex at each used group. With two participants that is the same as "everyone involved there"; with more, vertices without edges remained. Now a participant gets a vertex only where an event of the group lies on it.

**Status:** built. The feature `KnitFeature` (token `Knit`) holds the references of the sheets in the order of selection and the result (`KnitResult::Sheet` or `Solid`); in the protocol `FeatureSpec::Knit { bodies, result, tolerance }`, in the file `knit` (with `tolerance` where it has one). A solid among the selected bodies is `Parameter.NotSheet`; the errors of the operation come as `Operation.Knit.*` with the sheet, the faces or the edges as objects. The page is only on the tab "Surfaces": a field for the surface bodies (each selected via a face) and the choice of the result, which starts with "Surface body": a knit joins surfaces, and the solid is the choice for surfaces that close (it started with "Solid body" until 2026-11-29; bug report 2026-11-28-232058 took the failure of two open surfaces for a knit that cannot knit surfaces, and the text of `NotClosed` now names the other result). Part tests under `kernel/parts/knit/`: walls, bottom and lid as a solid (volume 2000), walls and bottom as a sheet, the same as a solid (fails with `NotClosed`), a bottom over half the base area (the long boundary edges are split: 15 edges, 10 vertices).

**Intended:** whoever requests a solid and cannot get one receives an error with the open edges instead of a sheet.

**Not planned in this step:** the merging of faces on the same surface (`merge_faces_along` exists; the faces keep their names here), several closed shells inside each other (cavity).

### Unknit

A feature of its own, only on the tab "Surfaces", the inverse of Knit: faces come off their bodies as sheets, or a body comes apart into its faces.

**Rule:** Unknit takes apart along edges and changes no geometry. The edge between two faces that come apart becomes two boundary edges on the same curve, one per face, and so do its vertices; every face keeps its name. Knit therefore finds the edges on each other and joins them again: the knit of all sheets of an Unknit is the body it came from, with its faces, edges, vertices and volume.

| Chosen | The sheets that come off | What is left of the body |
|---|---|---|
| faces of a solid or a sheet, neighbours together (the default) | one per connected piece of the chosen faces | a sheet with its name; in several pieces, a sheet per piece under that name |
| the same, neighbours apart | one per face | the same |
| all faces of a body, neighbours together | the skin of the body as one sheet; of a solid a closed one | nothing, the body is gone |
| a body | one per face, all under the name of the body, so that a reference to it names every piece (a later Knit of "the body" takes all of them) | nothing, it is the pieces |
| a face of a chosen body as well | as for the body alone | nothing |
| a sheet from which nothing comes off (a single face; all faces of a sheet, together) | none, it stays as it is; where nothing at all comes off, error `Parameter.NothingToUnknit` with what was chosen | the sheet, untouched |

**Keep the original** makes copies instead: the bodies stay as they are, and the sheets are the skin of the chosen faces at distance 0 (see Offset Surface), named after the feature and the faces they copy, taken apart as in the table. A copy of a single face of a sheet is no error, since something new results.

**What Knit cannot join again.** Unknit takes every body apart; the way back is Knit's, with its limits. A face that touches itself at a corner (a wall that a bore touches from inside: the edges of the bore pass twice through one vertex) keeps that vertex in the body, where the faces around it hold it together; alone, it has two fans there and gets a vertex for each, both at one place. Knit refuses such a sheet with the error for vertices below the minimum size: it takes two vertices of one sheet at one place for a detail that is too small, also where no edge runs between them. Two faces that come close to each other over a distance without a common edge or corner, e.g. a face and the inside of a very thin wall, can end in a failed intersection. Edges that run within the tolerance of each other near a corner can be split there into pieces below the minimum size. In the round trip over all part tests (`pm-testing unknit`, [development.md](development.md)) these are 12, 6 and 3 of 1478 bodies.

**Two faces on one surface.** Knit makes one face of two that lie side by side on one surface (see above). A body can hold such faces side by side (Split Line made them); taken apart and knit again, they are one face afterwards.

**Tangent edges.** An edge along which faces join tangentially may carry that as a mark (`EdgeRef::is_smooth`). A boundary edge does not, and Knit sets none: after Unknit and Knit the faces join as they did, but only by measurement (`joins_smoothly_along`).

**In the kernel:** `OperationsWorld::unknit(faces, together, name)` detaches the lanes along which the faces part (`World::detach_lane`), moves the faces into a new sheet per body, divides it into its connected pieces, and treats what is left as Delete Face does (`remaining_sheets`: a sheet per piece, a vertex per fan). The feature `UnknitFeature` (token `Unknit`) holds the references of the faces and of the bodies and the two options; with "Keep the original" it copies through the same function as Offset Surface (`sheets_beside`). In the protocol `FeatureSpec::Unknit { faces, bodies, together, keep }`.

**The page** has a field for the faces with the check box "Keep neighbouring faces together", a field for the bodies (each picked by a face) and the check box "Keep the original". It starts with the selection: selected faces are taken off, a body selected as such comes apart. The search finds the command by its names in other software as well ([ui/command-toolbar.md](ui/command-toolbar.md)).

### Offset Surface and Thicken

Two features on one operation: the **skin** of a set of connected faces is its offset by a distance d along the normals of the faces (d > 0 toward the front side, d < 0 toward the back). Offset Surface builds a skin as a new sheet; Thicken builds the solid between two skins of a sheet.

**Definition** (decided by the user on 2026-12-24, one for Offset Surface, Thicken, Hollow and Move Face). *Every point of the skin lies at the distance d on a normal of a Face of the base, or, over a sharp Edge whose Faces part on that side, on the offsets of both, each run on until they meet. The skin ends where the normals of the base end.* Where a sharp Edge ends at the boundary of the Faces, nothing is therefore run on beyond the plane across it, and an offset is cut by its neighbour only as far as that one reaches. [edge-ends.md](edge-ends.md) holds the table of these ends, their limits and what they replaced. An offset that comes out in two parts gives two sheets; no part is dropped for its size.

**Rule of the skin: the offset keeps the topology and replaces the geometry.**

1. **Each face lies on the offset of its surface,** the surface of the points S(u, v) + d · n(u, v). It has the parameters of the surface, so that a point of the face and its image have the same parameters (up to a fixed shift, e.g. along the axis of a cone).
2. **Each edge lies where the offsets of its faces meet.**
3. **Each vertex lies where its edges meet.**

What does not work out fails. The topology changes only where the images leave no other: a Face that keeps no region drops out ([Faces that vanish](hollow.md#faces-that-vanish)), a Vertex whose corners end at different points becomes several ([Vertices that split](hollow.md#vertices-that-split)), and a Vertex of the boundary at which a sharp Edge ends becomes the end of the new Edge and the images of the Vertex on the Faces beside it ([The end of a sharp Edge](edge-ends.md)).

**A round at the rim of the Faces chosen.** A Face turned inside out everywhere by the distance (a round whose radius the distance reaches) has no offset. Inside the sheet it is a gap that the Faces around it close. At the rim there may be nothing to close: where the round is tangent to its neighbour, the two share the image of their Edge, and the offset of the neighbour ends exactly there. The offset of the Faces is then that of the others alone, as if the round had not been chosen.

| The Faces turned inside out, by connected pieces | Offset |
|---|---|
| no Edge of the piece lies at the rim | a gap inside the sheet, closed by the Faces around it |
| an Edge at the rim, every Edge shared with a staying Face keeps its image (tangent), and those Edges are one run along one side of the piece | the piece drops out; the staying Faces keep the image of the run as their rim |
| an Edge at the rim, but the staying Faces are sharp against the piece | `SurfaceEnds`: they would end where their offset meets that of the piece, and there is none |
| an Edge at the rim, and staying Faces on two sides (the round between two walls) | `SurfaceEnds`: the two would have to meet each other across the piece |
| nothing stays | `SurfaceEnds` |

The rule belongs to Offset Surface alone. Thicken needs a side Face along every rim of the sheet, between images that both exist.

**The skin by 0 is a copy of the faces.** At d = 0 the offset of every surface is the surface itself, every edge lies where its faces already meet and every vertex where its edges meet: each object is its own image, and the skin is a new sheet on the same geometry. Nothing of it is a case of its own; it follows from the three rules (an edge between two faces at rest is its own image whatever its angle). Offset Surface therefore takes the distance 0 (a sheet whose faces are a copy of the faces chosen) and refuses only a negative one, since the side is chosen by its direction (*decided while translating old files, to be confirmed by the user*).

| Edge | New curve |
|---|---|
| boundary edge (one face) | its image: the curve with the same curve in the parameter plane on the offset of the surface |
| smooth edge between two faces (their normals agree along the edge) | its image; it is the same on both offsets |
| sharp edge | the intersection curve of the two offset surfaces: toward the convex side the faces grow up to it (mitre), toward the concave side they are shortened at it |

"Smooth" means as for extending: the normals deviate by less than shifts a point at distance d by the linear resolution.

| Vertex | New point |
|---|---|
| all its faces have the same normal there (one face, or only smooth edges) | its image P + d · n |
| on the boundary, at a sharp edge | the points of [the end of a sharp Edge](edge-ends.md#at-the-boundary-of-a-sheet) |
| otherwise | the common point of its new edges: the pair that meets most steeply determines it; every further edge must run through it |

An edge that has to go beyond its old end at its vertex (the boundary edges at the end of a fold toward the convex side) runs on along its curve. Where the image of a boundary Edge ends relative to the offset beyond the next Edge decides how:

| The image of the Vertex on the boundary Edge | The new end |
|---|---|
| the image of the Edge reaches the offset beyond from there | the nearest place it reaches it |
| it reaches it only beyond the end of the Edge, and the Curve of the Lane was fitted over the Edge in the parameter plane and leaves the Edge there | none, `EdgeLost`: a fitted Curve says nothing beyond its ends |
| the same, and the Curve of the Edge ends with its data (a branch of an intersection) | on the image along the Curves of the Lanes: there is no Edge to leave, and the Curves of the Lanes on the new Surfaces must lie on each other within the tolerance, else `EdgeLost` |
| lies on the kept side, and the Curve ends with its data (the Edge of an intersection, cut at the Vertex) | the Curve grows along the intersection of the Surfaces of its two Faces, as in [extending](nurbs-extension.md), until its image reaches the offset beyond; both ends grow into one Curve |
| lies on the side that is cut off, and the Edge starts tangentially to the offset beyond (a straight rim that runs into the foot of a round wall) | the first place on the Edge itself, walking from the Vertex to its other end |
| none of these gives a place | `VertexSplits` |

A cut-off end is told by the sharp Edge between the two Faces: at a concave one the Face lies before the other and loses what lies behind its offset, at a convex one it lies behind it and loses what lies before.

| Situation | Error |
|---|---|
| the distance reaches the centers of curvature of every face everywhere: a cylinder of radius 20 by 25 inward | `NothingLeft` with the face of the largest radius and that radius. The offset does not exist ([below](#when-nothing-is-left-of-an-offset)) |
| the distance reaches a center of curvature of the surface of a face: the focal distance of a free-form surface, a cylinder of radius 20 by 25 inward beside a face that stays | `SurfaceEnds` with the face |
| a face or edge would keep no extent or would reverse: the middle of three walls, 20 wide, shortened by 12 from both sides | `Collapses` with the edge |
| the new edges of a vertex do not meet in one point: an edge or face would have to arise there | `VertexSplits` with the vertex |
| at the rim of the Faces the offsets of two that cut into each other end apart, beside a side that leans out of the plane across their Edge, or a wall meets the mitre beside it again ([edge-ends.md](edge-ends.md#limits)) | `OverlapsAtRim` with the vertex. The skin exists there; its end is not built yet |
| two offset surfaces of a sharp edge do not intersect near the edge, or their intersection curve cannot be determined | `EdgeLost` with the edge |

#### When nothing is left of an offset

A point at the distance d above a place p of a Face belongs to the offset only if no other place of the Faces lies nearer to it. Let κ > 0 be the principal curvature of the Face at p towards the side of the offset, and 1/κ ≤ d. Along the direction of κ the distance from the point to the Face then has a maximum at p where 1/κ < d, so the places beside p lie nearer; where 1/κ = d, the points above the places along that direction fall together. So a Face with 1/κ ≤ d at each of its places has no part with an area on the offset, whatever the other Faces are; only at its rim, where it has no places beside one, it may hold single points or a line. If every Face is of that kind, nothing is left: `NothingLeft`.

The kernel decides it where it knows the first center over every place of the Face in closed form (`GeometricAlgorithmsSurface::offset_reach`), which lies at the distance

| Surface | on the side of the axis or of the middle circle of the tube | on the other side |
|---|---|---|
| Cylinder, Sphere | the radius | none |
| Cone | the radius at the place divided by the cosine of the half angle: on the axis | none |
| Torus of the radii R and r | r, on the middle circle; on a lemon (R < 0) r + R / cos v, on the axis | −R / cos v − r on the inner half of a ring, on the axis; none on the outer half |
| round of one radius | the radius, or less where the Edge it runs along bends more tightly | none, or not known |

The largest of these over the Face is what the failure names. Any other Face leaves the question open, and the failure is that of the construction.

From the distance in the failure on nothing is left: that is proven. Below it, that Face alone has points on the offset (for a round this is known only where the Edge bends less tightly than the ball); other Faces chosen with it may lie nearer to all of them, so for several Faces the distance is a bound and not the largest one that works.

**The offset of a surface:** plane, cylinder, cone, sphere and torus have an offset of the same kind (exact). Every other surface (NURBS, extrusion, sweep, loft, blend) gets a fit: a NURBS with the parameters of the surface that hits S + d · n over the region of the face in the parameter plane (enlarged by the reach) within the accuracy of a fit; its deviation goes into the tolerance of the edges. This is the general case, the analytic ones are optimizations and are tested against it.

Where the free rim meets a circular round whose offset shrinks to a Point, [the sheet of centres](blend-removal.md#offsetting-through-the-centres) closes the side with a sector. A greater thickness continues from the surviving walls. The following two-image construction applies on each regular interval.

**Rule of Thicken: the solid between two skins of a sheet,** the skin by +`front` and the one by −`behind` (a skin by 0 is the sheet itself), **closed by one side face per boundary edge:** the ruled surface that the normal of the face sweeps along the edge, C(t) + s · n(t).

| Where | What arises |
|---|---|
| face of the sheet | two faces, one per skin; the back one is oriented reversed. For a skin by 0 it is the face of the sheet itself under its name |
| boundary edge | one side face between its two images |
| vertex of the boundary | an edge between its two images: the segment between them. It lies on both adjacent side faces, otherwise the thicken fails (`SidesDoNotClose`) |
| vertex of the boundary at a sharp edge | the wall over the edge ends in the plane across it, with what [the end of a sharp Edge](edge-ends.md#the-wall-between-the-offsets) puts there |
| edge in the interior, vertex in the interior | nothing of their own: they occur in both skins; an Edge between nearly tangent Faces by the [table of its Curves](nearly-tangent-edges.md) |

When a Vertex on the sheet boundary cannot close, a free rim can already have collapsed. At a known corner, take the parameter of its meeting on the free Edge only if the image reaches that Point within the two tolerances. The other end must have one common image at the original parameter. A reversed or unresolved interval in Curve order then identifies the lost Edge, even if a different corner has no meeting. If several such Edges collapse at this Vertex, report the lowest Edge ID. Without this evidence retain the failure at the Vertex. The extra pass visits the Lanes of a failed open fan and needs no additional storage.

The complete boundary is checked before the sheet is consumed. A helical strip can have regular layers throughout and still meet another turn. For the same strip at smaller thickness the sides can cross while the layers are disjoint.

| Pair on the assembled boundary | Result |
| --- | --- |
| The Faces share an Edge or a Vertex | The local construction governs the join. The pair check cannot distinguish a second crossing from the shared boundary. |
| Two Faces share the segment between the images of a Vertex of the boundary, and their normals are opposite there | They lie on each other: restore the sheet and identify both sources. This is the corner of a slot across a bend, where the rim turns back by a right angle from one Face and forward by a right angle from the next: both sides lie in one plane, face away from each other and cover the same triangle. A solid of this shape exists, with a Vertex where the two rims cross instead of the segment; it is not built. |
| The enclosures separate, or intersection finds no Curve in both trimmed Faces | This pair supplies no crossing. Isolated contacts and inconclusive intersections give no proof of separation. |
| Two skins or sides of a single circular band cross | Try to unite its turns as described below. Keep the solid only when every temporary cap disappears, the boundary closes and the crossing check passes. |
| Two images of the same source still meet along a Curve | Restore the sheet and identify the source once. |
| Other Faces meet along a Curve | Restore the sheet and identify both sources. Side Faces refer to their rim Edges, a mitre to the sharp Edge it stands at. |

#### Overlapping turns of a thickened band

The goal is the boundary of the union of the material swept between the two skins. A circular section can remain regular while another turn of the same band cuts it. Use the two original skins and the ruled side Surfaces throughout. Building shorter bands independently would fit each side on a different interval and leave the subdivisions in the model.

For a round of radius r the length of the section derivative Sᵥ is r. A bound for the turn of its unit tangent on a station interval of length h is `h · max |Sᵤᵥ| / r`. Bisect any interval where either skin reaches a quarter turn within angular resolution. Two adjacent panels then span at most half a turn. This partition controls local turning. It does not certify separation in space.

| Stage | Requirement |
|---|---|
| Input | One sheet Face, two opposite circular blend Surfaces on the same open station range, with four rim Edges each |
| Interior station | A single arc on each skin, with both ends strictly inside the longitudinal Edges and on the same two side Faces across the skins |
| Side | The line between the two images follows a ruling within linear resolution |
| Separation | The four cuts form one ring, split into two copies by disconnecting the Lanes and separating the fans at their Vertices |
| Temporary closure | Each ring lies in a plane. Its two caps have opposite orientations and close different Shells |
| Assembly | Each panel passes the crossing check. Their Boolean union has one solid. Merge along the temporary subdivisions and check the topology and the remaining crossings |

The [intersection search](surface-junctions.md#disjoint-pieces-of-one-surface) must consider collisions of different windows on the same Surface. This includes an Edge of the first window that pierces the second one. The Boolean removes covered material and gives the exposed meeting Curves their Edges. An unsuccessful decomposition restores the input and preserves the original crossing diagnosis.

For n panels the construction adds O(n) Edges and Faces before the Boolean. Its candidate pairs cost O(n²) in the worst case. Only a detected crossing incurs this work.

The World checkpoint shares its arenas until a write. The check stores the boundary incidence and enclosures in linear space, considers at most a quadratic number of pairs and intersects only the remaining candidates until the first crossing in Body order. The result is a refusal when a crossing is found. Resolving intersecting turns into a different boundary would additionally require trimming the two patches and classifying the intervening material.

Side faces that lie next to each other on one surface (the two ends of a fold in a plane) merge as for every feature (`merge_faces_along`).

**The side face** is in the general case the ruled loft between the two images ([ruled-side.md](ruled-side.md)). Optimizations, each measured against the ruled surface and taken only if it hits it: the plane (a straight line on a planar face; a circle or a generator of a cylinder), the extrusion of the edge along the normal (every edge of a planar face) and the surface of revolution (a circle with which the normal turns: cone, cylinder, plane).

**The sheet is consumed:** the solid takes its place and carries its name. The faces of a skin by 0 keep their names; the faces of the other skins, the side faces and all new edges and vertices get their names at the end of the feature.

| Side | `front` | `behind` |
|---|---|---|
| front side (`front`) | t | 0 |
| back side (`behind`) | 0 | t |
| both (`both`) | t | t |

**In the kernel (the skin):** `GeometricAlgorithmsSurface::offset(distance, region)` gives the offset of a surface with the shift in the parameter plane and the deviation of a fit; the analytic forms are tested against the fit. `OperationsWorld::offset_faces(faces, distance, name)` plans the new geometry of all objects before it changes the World, and then builds a new sheet with the same topology:

| Step | What |
|---|---|
| 1 faces | per face the offset of its surface over its region, enlarged by the longest mitre at its sharp edges (d · tan(θ / 2) for the angle θ between the normals) (`SurfaceEnds`) |
| 2 edges | image or intersection curve according to the table above. The image is the curve on the offset with the shifted curve in the parameter plane; on a plane the shifted curve, for a line and a circle the same kind, measured against the curve on the offset. The intersection curve is the branch of the intersection of the two offsets that lies closest to the mitre in the middle of the edge, at most d away from it (`EdgeLost`) |
| 3 vertices | image where all normals agree; otherwise the point at which the new curves of the two steepest edges come closest, searched along both over a reach that doubles until they meet (from d to 32 · d); every further edge must hit it within its tolerance (`VertexSplits`) |
| 4 ranges | per edge the range between its new vertices in the direction of the old edge; if they overtake each other or no length remains, `Collapses`; if a curve ends before, `EdgeLost` |

An edge stored as smooth counts as smooth; otherwise the normals at five places of the edge decide. Where a fold meets the boundary, [edge-ends.md](edge-ends.md) tells where the new fold ends. The skin offsets a loft that runs straight on beyond the region of the face ([hollow.md](hollow.md#extension-of-the-loft)).

**Status Offset Surface:** built. The feature `OffsetSurfaceFeature` (token `OffsetSurface`) holds the references of the faces (of sheets or solids), the distance (≥ 0; at 0 the sheet is a copy of the faces) and `flip` (behind the faces instead of on their front side); in the protocol `FeatureSpec::OffsetSurface { faces, distance, flip }`, in the file `offsetSurface`. Faces without a common edge become separate sheets, one per connected piece; each is called `Body()`, each face `Face(source)`; edges and vertices get their names at the end of the feature. Errors: `Parameter.DistanceNegative` (below 0 or not finite), `Operation.Offset.NothingLeft` with the face and its radius, and `Operation.Offset.{SurfaceEnds, Collapses, VertexSplits, OverlapsAtRim, EdgeLost}` with the face, the edge or the vertex. The page is only on the tab "Surfaces": a field for the faces, the distance and the direction. Part tests under `kernel/parts/offset/`: the six faces of a block of 20 × 10 × 10 by 2 outward (a box of 24 × 14 × 14, 1736 mm²) and inward (16 × 6 × 6, 456 mm²), by 6 inward (`Collapses`), the four walls of an open box outward (760 mm²) and inward (440 mm²).

**In the kernel (Thicken):** `OperationsWorld::thicken(sheet, front, behind, name)` plans both skins and every side face before it changes the World. Then it builds the skins (a skin by 0 is the sheet itself), turns the back layer around (`reverse_shell`), puts all faces into a new solid with the name of the sheet and inserts per boundary edge the side face and per vertex of the boundary the segment between its two images. The sheet and the bodies of the skins disappear.

The side face of a boundary edge is the first candidate on which the two images of the edge and the segments at its vertices lie within the tolerance and which hits the ruled surface C(t) + s · n(t) at 5 × 5 places:

| Candidate | When it is the ruled surface |
|---|---|
| the plane through the tangent of the edge and the normal at its middle | a straight line on a planar face; a circle or a generator of a cylinder; a meridian of a sphere |
| the cylinder or the cone about the axis of a circle | the normal runs along the axis (the boundary of a planar disc) or turns inclined with the circle (a circle of latitude of a sphere or a cone) |
| the extrusion of the edge along the normal | the normal is the same along the edge: every edge of a planar face |
| the ruled loft between the two images over the parameter of the edge ([ruled-side.md](ruled-side.md)) | always; the general case |

If the images lie on a candidate but the segment at a vertex lies on none, that is `SidesDoNotClose` with the vertex; if no candidate carries the images, or the boundary edge starts and ends at the same vertex, `SideFails` with the edge. The errors of a skin come as those of the thicken. The side faces that lie next to each other on one surface are merged by the feature after the operation (`merge_faces_along` along the segments at the vertices).

**Status Thicken:** built. The feature `ThickenFeature` (token `Thicken`) holds the references of the sheets, the thickness (> 0) and the side (`ThickenSide::Front`, `Behind`, `Both`); in the protocol `FeatureSpec::Thicken { bodies, thickness, side }`, in the file `thicken`. The solid carries the name of its sheet; the faces on a new skin are called `Front(source)` and `Back(source)`, the side faces `Side(boundary edge)`. Errors: `Parameter.LengthNotPositive`, `Parameter.NotSheet` and `Operation.Thicken.{SurfaceEnds, Collapses, VertexSplits, OverlapsAtRim, FacesPart, SidesDoNotClose, SideFails}`; `FacesPart` carries the angle between the Faces, and it and the errors that name a Vertex carry their place, which the view marks. The page is only on the tab "Surfaces": a field for the surface bodies (each selected via a face), the thickness and the side. Part tests under `kernel/parts/thicken/`: the four walls of an open box by 2 in front (1360 mm³), behind (1040 mm³) and on both sides (2400 mm³), ten faces each, and by 6 behind (`Collapses`). The tests of the operation recompute the two walls at a right angle from the observation below (3870, 3330 and 7200 mm³, eight faces), a tube, a disc and a piece of a sphere.

**Not built:** the ends of folds in the [limits of the rule](edge-ends.md#limits), the offset of a whole solid (shell) and uniting the thicken with existing solids (the Boolean exists for that).

## Costs

Like the solid: O(objects of the profile × segments of the path). Per segment of a contour a vertex and an edge of the profile are added, which the feature removes again; the caps and their lanes are dropped. Splitting into bodies costs one pass over the faces of the World per call.

## Stages

1. **Operations:** the profile of contours in the product, the three `*_curves`. Each test checks the sheet against the solid of the same contour: equal side faces.
2. **Sketch and features:** `Sketch::contours`, `ProfileResult`, Extrude, Revolve, Sweep.
3. **API, protocol, file.**
4. **UI:** the pages of Extrude, Revolve, Sweep.
5. **Loft:** first closed sections (5a), then open ones (5b); feature, protocol and UI follow.

Every stage keeps main green.

## Status

All stages are built: Extrude, Revolve, Sweep and Loft build solids or sheets from open and closed contours, from the kernel to the page of the feature.

What came along in building and follows from the principle, without a rule of its own:

- Side faces on the same surface merge as for the solid (`merge_swept`), e.g. bottom and top of a square along a line and an arc in the same plane; the merged face carries both names.
- For half a turn the copies of a radial line at the start and at the end lie on one straight line; they become one edge with both names.
- The error for a profile from several sketches is now called `ProfileFromDifferentSketches` (before `RegionsFromDifferentSketches`), because it also concerns curves.
- The profile of a feature is resolved at one place per sketch (`resolve_profiles`): one group for a profile that is swept; the loft makes one section of the regions of a group and one of each chain of its curves.

A deviation from the signed-off draft: there `Surface { curves }` stood next to the regions of the feature. But two lists lose the order in which regions and curves were selected, and the loft reads it as the order of its sections. Built is therefore one list `profile` and `Surface` without data (see section 3).

## Not in this rebuild

- Planar Surface, Knit, Offset Surface, Thicken and Cut With Surface are built (see above).
- Ends of an extrude that trim a sheet (see table).
- A vertex on the axis between two edges next to the axis: would need one vertex per fan of faces.
- STEP export of sheets (`StepWriteError::NotSolid` stays).
- A loft between curves that lie in one plane (`SectionAlongLoft`, `TooShort`), other than straight ones whose plane is read from them: the course of the loft leaves the plane of each section, as for the solid.
- A loft through closed chains of curves without an area as reference, e.g. mixed with open ones (`SectionsOpenAndClosed`).
