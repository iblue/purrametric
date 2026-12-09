# Thin features: walls of sketch contours swept by Extrude, Revolve and Sweep

Status: draft, not signed off.

This document specifies the thin feature of Extrude and Revolve, and with them of Sweep: the contours of a sketch, open or closed, thickened in their plane into a wall, and the wall swept by every option of those features. The Rib, which grows from contours of a sketch as well, is specified in [rib.md](rib.md). The options of Extrude a wall combines with are in [extrude-start-draft.md](../extrude-start-draft.md); the offset with mitres and the union by the winding number are the rule of the offset of a solid in [hollow.md](../hollow.md), here in the plane. How the code is documented is in [writing-docs.md](../writing-docs.md).

## Goal

1. Old part files (`.fwpart` of the earlier code base) whose `extrude` or `revolve` has a `thin` block open with the same solids: the tutorial parts `tut-channel`, `tut-arcWall` and `tut-thinCup`, the fixtures `hole-and-cut-through-a-blend-beside-its-torus-piece-011322`, `fillet-mitre-at-a-sharp-third-edge-011322`, `chamfer-slot-rim-over-rounds-of-its-size-160552` and the bug report `2026-10-18-160033-edge-loop-broken`. These are all 7 files of the corpus with a thin feature (640 part files, top-level features): 6 extrudes and 1 revolve, with the side `both` (5) or `front` (2) and never `back`, two of them as a cut, two with a second direction, none with a draft. Today the translator refuses them (`unsupported("a thin extrude")`, `unsupported("a thin revolve")`).
2. A user draws a U of three lines, picks it, chooses Thin with 2 mm to the outside and extrudes it: a channel with sharp corners. The same with an arc, a spline, a closed outline (a tube), a region (its outline), and with every option of Extrude and Revolve: end conditions, two sides, symmetric, draft, start offset, direction, new body, add, remove, intersect; and along the path of a Sweep.
3. One rule decides the shape of the wall in every case, including corners, tangent chains, splines, touching and overlapping contours; a case it does not cover fails with an error that names the objects.

## Principle

### 1. A thin feature sweeps the wall of its contours

A solid Extrude, Revolve or Sweep sweeps the area of its regions; a surface sweeps their contours as sheets. **A thin feature sweeps the wall of the contours: the area between the offset of every contour by f to its front and its offset by b to its back**, closed by straight caps at the ends of an open contour. The contours are those a surface sweeps (`Sketch::contours`): the loops of the profiles of the chosen regions, and the chains of the chosen curves. The wall is a profile like the area of a region: from there on the feature does exactly what it does with regions (section 5). Nothing of Extrude or Revolve learns about walls.

**Front and back.** The front of a contour lies right of it seen from +z, as the front of what a contour sweeps (the module of `Sketch::contours`). So the outer loop of a region runs counterclockwise and its front is outside the region; a hole runs clockwise and its front points into the hole: **the front of a region's outline is always away from the region.** A closed chain of curves runs counterclockwise like the outline of the area it encloses: front outside. An open chain runs as its path runs (from the end of its entity with the smallest name); its front is right of that direction.

The distances are a parameter of the feature (`ThinWall`, section "Feature definition"): f in front, b behind, f ≥ 0, b ≥ 0, f + b > 0. On a side with distance 0 the offset is the contour itself.

### 2. The offset of a contour: pieces moved, joined where they cross

A contour is a sequence of pieces s₁ … sₙ (segments) with a corner between consecutive pieces, closed or with two ends. Its offset by a distance d > 0 to one side:

1. **Every piece is moved by d.** A line along its normal, an arc keeps its centre and changes its radius, every other curve by `Offsets` (exact for lines and circles, a fit otherwise). A moved piece must be regular: on the side of its centre of curvature the distance stays below the radius of curvature everywhere.
2. **Every corner joins the two moved neighbours at their crossing nearest the corner**, each neighbour taken with its natural continuation beyond the corner. The natural continuation is that of `Offsets`: a line goes on straight, a circle as that circle, any other curve along the circle of its curvature at the end (a line where the curvature is zero); moved by d, it is a line or a concentric circle. On the inner side of a corner the moved pieces cross before their ends and are **cut back**; on the outer side they part and are **continued** until they cross, which closes the corner with a **mitre**. One rule for both sides: the crossing nearest the corner.
3. **At an end of an open contour** the moved end piece ends at the normal of the piece at its end point; there is no corner.

This is the offset of the sketch's own Offset derivation (`Derived::offset`, Offset Entities) on the inner side of a corner, which cuts back to the crossing nearest the corner and fails where the offsets cross nowhere. On the outer side that derivation closes with an arc about the corner, as it is built and as common sketchers offset, and the wall with a mitre: the two differ in the join of the outer side alone, which is a parameter of the one offset both are built on (Algorithm). The mitre is what the earlier code base built for thin features (carrier crossings, square end caps) and what the offset of a solid does in [hollow.md](../hollow.md), in the plane. The old files need it: the volume of `tut-channel`, 10023.451332 mm³, is that of the U with square outer corners less the hole through its bottom; arcs at its two outer corners would give 103 mm³ less.

Three consequences of the one rule are decided with it, not left to a comparison. **The continuation is the natural one** (`Offsets`), also for arcs and splines on the outer side of a corner: it is the one the kernel has, and the one the old offset used for arcs. **A mitre has no limit of its length:** a bevel above some length would be a constant justified by nothing in the kernel. **Continued neighbours that cross nowhere fail** (`WallCornerOpen`): the earlier code base rounded such a corner, a second rule beside the mitre chosen by whether the first has a result. and would have to be stated for all corners.

**Corners**, by the tangent a arriving at the corner K and the tangent l leaving it:

| Corner | Decided by | Offset on the side of distance d |
|---|---|---|
| tangent: the moved end of sᵢ and the moved start of sᵢ₊₁ coincide | the moved points | joined at that point, no crossing needed |
| turns left (a × l along +z) | the turn | front: continued to the crossing (mitre); back: cut back to the crossing |
| turns right | the turn | front: cut back; back: continued (mitre) |
| reverses: a and l parallel in opposite sense | the turn | fails (`WallReverses`): no crossing on the outer side |

**Which crossing.** Two circles, or a line and a circle, can cross twice. X is the crossing nearest to the corner K, as `Derived::offset` chooses it today. The rule prefers neither piece, so a contour run backwards gives the same wall with front and back exchanged.

**A moved piece must keep its length.** After both of its corners are joined, a moved piece runs from the crossing at its start to the crossing at its end in the direction of the piece. Where the crossings meet or pass each other (a piece shorter than its cut-backs, the bottom of a U narrower than its walls), or where the moved piece is not regular (an arc with the distance on its concave side at or above its radius, a spline with a radius of curvature below the distance), the piece has no offset on that side, and the wall fails (`WallTooThick` with the entity). Its neighbours meeting in its place would be the rule of faces that vanish in [hollow.md](../hollow.md); it is not part of this work (open point 1).

### 3. The wall of a contour lies between its two offsets

- **An open contour:** the loop that runs along the front offset in the direction of the contour, along the cap at its end from the front offset to the back offset, back along the back offset, and along the cap at its start. A cap is the straight segment along the normal of the end piece at the end point, from the back offset to the front offset.
- **A closed contour:** two loops, the front offset in the direction of the contour and the back offset against it; for a closed contour of one piece (a circle) two concentric curves.
- **A side with distance 0:** its offset is the contour itself, which then bounds the wall.

Every loop runs with the wall on its left. The wall is the area these loops wind around at least once. Where the loop of a contour does not cross itself, that is simply the area it encloses. Where far parts of one contour come closer than their walls are thick (a C whose tips overlap, an S, a spiral), the loop crosses itself and the part between is enclosed twice: still at least once.

**Why the winding number is exact here.** Every piece of the contour has a cell: the area its band covers between its two joints. In the coordinates of the piece (the parameter t along it, continued beyond its ends by its natural continuation, and the signed distance across it, from the back offset to the front offset) the cell is the part of the strip between the joint at its start and the joint at its end. A joint is a path from the crossing on the front through the corner K to the crossing on the back; at a tangent corner it is the normal through K, at an end of an open contour the cap. The map from those coordinates to the plane is regular over the strip and keeps its orientation, because no moved piece is irregular (the distance stays below the radius of curvature on the side of the centre, section 2), and the cell is a proper part of the strip, because no moved piece passes its own crossings. So the loop of a cell winds around a point as often as the cell covers it: once where the band lies simply, more often where one piece bends back over itself (an Ω whose tips come closer than the wall is thick), never a negative number. A joint belongs to the two cells of its corner and runs through them in opposite directions, so it cancels: the loops of the contour are the sum of the loops of its cells, whatever the shape of the joints. The winding number at a point is therefore the number of times the cells cover it, and the area where it is at least 1 is their union. This needs the failures of section 2: a piece cut back past itself would give a cell run around the other way, which subtracts. It is also why the wall is not the union of bands with square ends at every piece: at a sharp corner such a band reaches past the other leg, where a cell, closed by the joint through the crossing, does not.

### 4. The walls of a profile are one area: winding number at least 1

The walls of all contours of the feature are one area: **the set of points the loops of all contours wind around at least once**, as the solid of a shell is the set where the offset winds at least once ([hollow.md](../hollow.md)). By section 3 it is the union of the walls. It is computed with the arrangement of the sketch: the curves of all loops cut at their crossings, the areas between them traced, the winding number of every area at one interior point (`PlanarLoop::winding` of pm-geometric-algorithms, the winding number the regions already nest their cycles with, summed over the loops), the areas with winding at least 1 kept and joined where they share an edge, as neighbouring regions join into profiles. Walls that overlap unite: it follows from the winding number, and an error there, as the earlier code base gave (`ThinTooThick`), would be a rule without a reason in the geometry.

| Situation | Result |
|---|---|
| walls of two contours that overlap | one wall, their union |
| far parts of one contour whose walls overlap | one wall, their union |
| walls that touch along a piece | one wall |
| walls that touch only in a point | two profiles (as regions that touch in a point) |
| two contours that cross | the union of their walls, the crossing filled |
| the end of one open contour on the middle of another (a T) | the union of the two walls |
| a region and a curve of its outline both chosen | the same contour twice; the wall once |

### 5. The wall is a profile: every option acts on it as on a region

The walls of section 4 are profiles (an outer contour and holes) of the same kind as the profiles of regions. Every step of Extrude and Revolve after the profiles is unchanged:

| Option | On the wall |
|---|---|
| blind, two sides, symmetric, through all, up to vertex, plane, face, surface, next body, body; offsets of ends | as for a region: the wall is swept, cut where it ends (`bounded_tools`) |
| start offset | the wall moves with the start plane, as a region does |
| direction oblique to the sketch | the wall is swept along the direction; its thickness lies in the plane of the sketch |
| draft outward or inward | the boundary of the wall moves outward or inward as the boundary of a region does: an outward draft thickens the wall away from the sketch, an inward one thins it (the earlier code base did the same); a wall of a spline or an ellipse has no drafted surface (`SweepError::Unsupported`), as a region of one. A contour drafted with a wall of one thickness at every height would be another principle (drafted walls, not a drafted profile) and is not built |
| new body, add, remove, intersect | as for a region (`ToolOperation::apply`) |
| revolve one side, two sides, symmetric, full turn | as for a region: a segment of the wall on the axis gives no face (a cap at an end on the axis), a wall on both sides of the axis fails (`SweepError::CrossesAxis`) |
| sweep along a path (Sweep shares `ProfileResult`) | the wall is a planar profile and sweeps as one |
| loft (Loft shares `ProfileResult`) | not built: which wall of one section belongs to which wall of the next has no rule. A Loft with `Thin` fails (`ParameterError::ThinLoft`), and the UI does not offer it |

### 6. Names

The names follow from the names of the sketch and from the table of the swept cells of a profile, which stays as it is (`cell_name` in the tool module):

| Object of the wall in the sketch | Its name (made by the sketch) | Face of the swept wall (made by the feature) |
|---|---|---|
| the moved piece of entity E on the front, cut back or continued | `Front(E)` | `Side(Front(E))` |
| the moved piece of E on the back | `Back(E)` | `Side(Back(E))` |
| the cap at the end P of an open contour | P, the point of the sketch | `Side(P)` |
| — | — | caps `Start(sources)` and `End(sources)`, sources the chosen regions and curves whose contours the wall profile joins, sorted |

The edges between side faces are named by the namer from their faces; the edges along the vertex at the end of an open contour carry the name of the point as for a surface (`SideEdge(P)`). Several pieces of one moved curve (the outline of a wall cut by another wall) are faces of one name, told apart by the namer as twins. A distance of 0 changes no name: with `Front(t)` the face on the contour itself is `Side(Back(E))`, the back offset at distance 0. No name depends on the distances, the kind of a corner or the number of pieces, so a reference to a face of the wall survives a change of the thickness. The table of the swept cells gets no row for walls: `Front(E)` as the name of the face itself, as Thicken names its faces, would need one.

### 7. Failures

| Case | Error | Objects and data |
|---|---|---|
| a thickness not above 0 | `ParameterError::LengthNotPositive` | the thickness |
| a moved piece is not regular, or its crossings meet or pass each other | `SketchError::WallTooThick` | the entity |
| the moved neighbours at a corner, continued, do not cross; or cross twice at equal distances from the corner in different points | `SketchError::WallCornerOpen` | the two entities |
| a corner reverses the contour | `SketchError::WallReverses` | the two entities |
| three or more curves meet at one point | `SketchError::NotAChain` (exists) | the curves |
| a Loft with `Thin` | `ParameterError::ThinLoft` | — |
| a piece of the outline of the wall below the minimum size (e.g. a thickness below it) | `SketchError::BelowMinimumSize` (exists) | the entities of the pieces |
| the sketch is a Surface Sketch or a 3D Sketch | `SketchError::PlanarOnly` (exists) | the sketch |
| everything after the profile | as for a region | as for a region |

### Complete table of cases

| Case | Wall | Follows from |
|---|---|---|
| line, open | rectangle, square ends at both end points | offset, caps |
| polyline, open (the U of `tut-channel`) | sharp mitres on the outer side of every corner, cut back on the inner side | corner rule |
| arc, open (`tut-arcWall`) | annular sector, ends along the radii | offset, caps |
| arc with the distance on its concave side at or above its radius | fails `WallTooThick` | moved piece regular |
| circle, ellipse, closed spline | the area between two closed offsets | offset |
| closed polyline, rectangle (a tube) | a frame with sharp corners outside and inside | corner rule |
| tangent chain (line–arc–line, a slot) | the moved pieces meet at their moved points, no mitre | corner rule |
| an inner fillet with a radius below the distance | fails `WallTooThick` (open point 1) | moved piece regular |
| spline in a chain | the moved piece a fit; on the outer side of a corner its continuation along the circle of its end curvature | offset, corner rule |
| line meeting an arc at a corner whose continued offsets miss | fails `WallCornerOpen` | corner rule |
| a corner that turns back on itself | fails `WallReverses` | corner rule |
| a piece shorter than its cut-backs (a step on the inner side, the bottom of a U narrower than its walls) | fails `WallTooThick` (open point 1) | moved piece keeps its length |
| region | the wall of its outline, front away from the region | front and back |
| region with a hole | two walls, both fronts away from the region | front and back |
| two neighbouring regions | the wall of the outline of their joined profile, not of the common edge | `Sketch::profiles` |
| regions and curves mixed | the union of their walls | union |
| walls that overlap, touch or cross; far parts of one contour that overlap | their union | union |
| a branch: three curves at a point | fails `NotAChain` (open point 2) | `Sketch::contours` |
| the end of one contour on the middle of another (a T, the bar one curve) | two contours; the union of their walls | union |
| front only (f = t, b = 0), back only, symmetric, two sides | the same rule with the other distances | distances |
| every option of Extrude, Revolve and Sweep | as for a region | section 5 |
| a Loft | fails `ThinLoft` | section 5 |
| a Surface Sketch or a 3D Sketch | fails `PlanarOnly` | the wall lies in a plane |

There is no special case. Lines and arcs are moved in closed form, which is `Offsets`' own optimization of its fit and tested against it there; the crossings of lines and circles are in closed form for the same reason.

## Feature definition

### Parameters

The thin feature is a third kind of result of a profile, beside the solid and the surface: `ProfileResult::Thin { operation: ToolOperation, wall: ThinWall }` in `pm-features` (module `tool`).

| Result | References of the profile | Swept | Bodies |
|---|---|---|---|
| `Solid(operation)` | regions | their areas | solids, then the operation |
| `Thin { operation, wall }` | regions and curves | the wall of their contours | solids, then the operation |
| `Surface` | regions and curves | the contours | sheets |

`ThinWall`, in `pm-features` (module `tool`): the distances of a wall to the front and the back of its contours, lengths in mm.

| Variant | Front f | Back b | Range |
|---|---|---|---|
| `Front(t)` | t | 0 | t > 0 |
| `Back(t)` | 0 | t | t > 0 |
| `Symmetric(t)` | t / 2 | t / 2 | t > 0 |
| `TwoSides { front, back }` | front | back | both > 0 |

`ThinWall::distances(&self) -> (f64, f64)` gives (f, b), exactly 0 on the side without thickness (`Front` and `Back`), so that the offset there is the contour itself. The variants keep the intent of an edit: `Symmetric` stays symmetric when its one number changes, as `ExtrudeExtent::Symmetric`. Invariant: none; the ranges are checked when the feature regenerates (`LengthNotPositive`), so that the parameters of a page can be invalid while the user types.

`ProfileResult::profile_kinds` and `section_kinds` give `Thin` the kinds of `Surface` without edges (regions and curves of a sketch: a wall lies in the plane of a sketch). `ProfileResult::scope` and `resolve_scope` give `Thin` the scope of its operation, as `Solid`.

### References

The profile: regions and curves of one planar sketch, resolved as for a surface (`resolve_profile`); the scope of the operation as for a solid; the ends, the axis and the direction as for every Extrude and Revolve. A curve chosen as the axis of a Revolve may lie in the same sketch; it is not part of the profile (the profile lists what is swept).

### Regeneration, suppression, rollback

- **Regeneration:** every time from the references, as Extrude and Revolve. A moved or changed curve changes the wall; the names stay (section 6), so later features keep their references to the faces of the wall.
- **A reference that does not resolve:** fails as for a solid profile (`FeatureError::Reference`).
- **Suppression and rollback:** as for every feature: a suppressed thin feature does nothing; rolling back before it removes its bodies from the state.
- **Mirror and pattern of features:** a mirrored copy of a sketch keeps its content in its own coordinates with the normal reversed (`ExtrudeFeature::reflect`); the front of a contour lies at the same points of the copy, so the wall of the copy is the image of the wall. `reflect` changes nothing of `ThinWall`.
- **Switching the kind:** Thin to Solid keeps the regions and the operation, the curves go (a curve bounds no area); Thin to Surface keeps the profile and drops operation and wall; Solid or Surface to Thin takes the default wall (section "UI").

### Protocol and file

- `pm-protocol`: the protocol type of the result gets the variant `Thin { operation, wall }` with `ThinWallSpec` (`front`, `back`, `symmetric`, `twoSides`), lengths as numbers. The type derives `Eq` today; with lengths it derives `PartialEq` only, and the places that need `Eq` are adapted.
- `pm-api` file: `Extrude`, `Revolve` and `Sweep` get an optional field `thin: Option<ThinFile>`, absent and not written for a solid or a surface, so that every existing file stays as it is; an older kernel refuses a file with it as an unknown field instead of misreading it. `ThinFile` is `{ front: f64 } | { back: f64 } | { symmetric: f64 } | { twoSides: { front, back } }`. A file with `thin` and the operation `surface` is malformed and refused.

## Algorithm

### In Extrude, Revolve and Sweep

The step of `ExtrudeFeature::regenerate`, of `RevolveFeature::regenerate` and of `SweepFeature::regenerate` that forms the profiles gets one arm: for `Thin`, the profiles are `Sketch::walls(regions, entities, f, b)` instead of `Sketch::profiles(regions)`; every later step is the arm of `Solid` with these profiles, called with the same functions (`prism`, `drafted_prism`, `bounded_tools`, `swept_tool`, `ToolOperation::apply`). The two arms share their code; only the call that makes the profiles differs. The names passed to the ends (`side_end`, `EndNotReached`) are the sources of the wall profiles. `regenerate_on_faces` (Surface Sketch) is not reached: a thin feature on a Surface Sketch fails before with `SketchError::PlanarOnly`. `LoftFeature::regenerate` fails with `ParameterError::ThinLoft` before it resolves anything.

### The offset of a chain of curves in a plane (pm-geometric-algorithms, module `offset`)

The offset of section 2 computes only with a chain of curves, a plane and a distance. The chain is the type the kernel has (`CurveChain` of pm-geometry: pieces of curves end to end, each run in a direction, open or closed; a second chain type is not introduced), and the offset is an operation on it in the lowest crate that has what it needs, beside `Offsets`: an extension of the type, as the rebuild of a chain is ([edit-curve.md](edit-curve.md)). Both the wall and Offset Entities use it.

- `GeometricAlgorithmsCurveChain::offset_in(&self, plane: &Plane, distance: f64, join: Join) -> Result<Vec<MovedPiece>, ChainOffsetError>`: the offset of section 2 of a chain that lies in `plane`, to the left of its direction seen from the normal of the plane for a positive distance, to the right for a negative one (the sign convention of `Offsets`). `Join::Mitre` joins every corner at the crossing nearest it (the wall); `Join::Round` joins the outer side of a corner by an arc about the corner and the inner side at the crossing (Offset Entities). A `MovedPiece` is the moved curve of a piece over its range between its two joints, or an arc of a round join, with the index of its piece or corner.
- `ChainOffsetError`: `NotRegular { piece }`, `Vanishes { piece }`, `NoCrossing { corner }`, `Reverses { corner }`, with indices; the callers map them to the errors of their layer with names (`WallTooThick`, `WallCornerOpen`, `WallReverses`; `NotOffsettable` for Offset Entities).

Each piece is taken into the parameter plane of the plane with `GeometricAlgorithmsCurve::in_plane`; a moved piece is `Offsets::curve` between the feet at its two joints, which is the moved line or the circle about the same centre where the piece is one, and a fit otherwise.

`Derived::offset` is rebuilt on `offset_in` with `Join::Round`: its own moving of lines and arcs (`Moved`) and its crossing of neighbours go. Two implementations of one offset would be an architectural error; this rebuild is part of the work. Which curves the derivation offsets stays its own decision: it refuses ellipses and splines today, whose offsets are no entities of a sketch, and that does not change here.

### `Sketch::walls` (pm-sketch, new module `wall`)

`Sketch::walls(&self, regions: &[Name], entities: &[EntityId], front: f64, back: f64) -> Result<Vec<SketchProfile>, SketchError>`:

1. **Contours:** `Sketch::contours` of the regions and entities (errors as there, `NotAChain` among them); a sketch that is not planar fails with `PlanarOnly`.
2. **Loops of every contour:** `SketchContour::wall_loops(front, back)` (below).
3. **Arrangement:** the named curves of all loops cut at their crossings into a plane graph, the order at the nodes, the cycles and their nesting: steps 1–10 of the regions, run on these curves instead of the entities of the sketch (next section).
4. **Winding:** for every area of the arrangement an interior point (`Region::interior_points`) and the sum of the winding numbers of all loops of step 2 at it (`PlanarLoop::winding`; a ray that does not decide is cast from the next interior point, as the regions do for their nesting).
5. **Profiles:** the areas with winding at least 1, joined into profiles where they share an edge, their common edges gone and consecutive pieces of one curve joined: steps 2–6 of `Sketch::profiles`, unchanged, on these areas. The sources of a profile are the chosen regions and entities whose contours have a loop in it, sorted by name.
6. **Minimum size:** as for profiles (step 7 of `Sketch::profiles`).

`SketchContour::wall_loops(&self, front: f64, back: f64) -> Result<Vec<WallLoop>, SketchError>` (pm-sketch, module `wall`, `pub(crate)`):

1. The contour as a `CurveChain` (its segments as pieces, in the plane z = 0 of the sketch).
2. Per side with a distance above 0 (compared exactly: `ThinWall::distances` gives exactly 0), `offset_in` by −f (front, to the right) or +b (back, to the left) with `Join::Mitre`; its errors mapped to `WallTooThick`, `WallCornerOpen`, `WallReverses` with the entities of the pieces. A side with distance 0 is the contour itself.
3. The moved pieces named `Front(E)` or `Back(E)` (created by the sketch, as its regions are), the caps of an open contour named after its end points (`SketchContour::ends`).
4. The loops of section 3: one for an open contour, two for a closed one, each running with the wall on its left.

`WallLoop` is a closed list of named curves with their ranges and senses. Invariant: closed within the linear resolution, the wall on its left. Established by `wall_loops`.

### Shared with the regions: one arrangement for entities and for any named curves

The regions of a sketch and the walls are one algorithm on different curves: the arrangement (`Sketch::arrangement`, and `cut_curves`, which already takes any `NamedCurve`), the order at the nodes, the cycles, their orientation and nesting, the loops of an area, the joining into profiles. Today steps 6–12 of the regions and the joining of the profiles take the regions of the sketch itself. Before the wall is built they are rebuilt as functions of an arrangement of named curves, which the regions call with the curves of the entities and the walls with the curves of their loops; the names of the regions (step 12) stay with the regions. Two implementations of the arrangement would be an architectural error; this rebuild is part of the work.

### Tolerances

| Decision | Quantity | Helper and tolerance | `Within` |
|---|---|---|---|
| a thickness above 0 | a parameter as given | `compare_exact` against 0, as `positive` in Extrude | — (exact) |
| a side without thickness | f or b from `ThinWall::distances` | `compare_exact` against 0: exactly 0 by construction | — (exact) |
| tangent corner | the moved end of sᵢ and the moved start of sᵢ₊₁ | `coincides(p, q, LINEAR_RESOLUTION)`, as `Derived::offset` decides it today | — (two-valued: joined there or not) |
| the side a corner turns to | the leaving tangent against the normal of the arriving one | `side_within(l, a⊥, d, LINEAR_RESOLUTION)`: the moved ends part by the angle times the distance d | fails `WallReverses`: the ends part (row above) although the tangents are parallel, so the contour reverses |
| an arc is regular | the distance d on its concave side against its radius r | `compare_with_tolerance(d, r, LINEAR_RESOLUTION)` | fails `WallTooThick`: the moved arc has no length |
| any other curve is regular | — | `Offsets` decides (`NotRegular`), with its own tolerance | — |
| which crossing is X | the distances of the two crossings from K | `compare_with_tolerance(X₁.dist(K), X₂.dist(K), LINEAR_RESOLUTION)` (today `compare_exact`, a tie keeping the first: it becomes three-valued) | `coincides(X₁, X₂, LINEAR_RESOLUTION)`: one point; otherwise fails `WallCornerOpen` |
| a moved piece keeps its length | the parameters of its two joints on the base curve | `compare_parameters` | fails `WallTooThick`: the joints meet |
| nodes, crossings, curves lying on each other | positions | the arrangement, `LINEAR_RESOLUTION` (unchanged) | as in the arrangement |
| winding number | integers | — | — |

### New and changed, by crate

| Crate | What |
|---|---|
| `pm-geometric-algorithms` | `GeometricAlgorithmsCurveChain::offset_in`, `Join`, `MovedPiece`, `ChainOffsetError` in the module `offset` |
| `pm-sketch` | module `wall`: `Sketch::walls`, `SketchContour::wall_loops`, `WallLoop`; the regions and profiles as functions of an arrangement of named curves; `Derived::offset` on `offset_in`; `SketchError::WallTooThick(Name)`, `WallCornerOpen(Vec<Name>)`, `WallReverses(Vec<Name>)` |
| `pm-features` | `ProfileResult::Thin`, `ThinWall`; the arms in Extrude, Revolve and Sweep; `ParameterError::ThinLoft`; the doc tables of `ProfileResult` and of the `regenerate` of each |
| `pm-protocol` | the variant of the result and `ThinWallSpec`; `Eq` dropped where lengths enter |
| `pm-api` | mapping spec ↔ feature; file field `thin` |
| `pm-testing` | the translator (section "Translation of old files") |
| UI | the result kind `thin` and its section (section "UI") |

No new crate, no new dependency. `pm-sketch` stays below `pm-features`: it knows contours and distances, not features.

## Contracts

`GeometricAlgorithmsCurveChain::offset_in(plane, distance, join)`:
- **Preconditions:** `distance` finite and not 0; the chain has the invariant of `CurveChain` and lies in `plane` (each piece has a curve in its parameter plane, `in_plane`; a violation is a bug of the caller).
- **Postconditions:** per piece one moved curve, in the order of the chain, each running in the direction of its piece from the joint at its start to the joint at its end; consecutive moved pieces (and the arc of a round join between them) meet within the linear resolution; for an open chain the first and last end on the normals of their pieces at the ends of the chain.
- **Errors:** `NotRegular`, `Vanishes`, `NoCrossing`, `Reverses` with the index of the piece or corner.
- **Cost:** below.

`Sketch::walls(regions, entities, front, back)`:
- **Preconditions:** at least one region or entity; every entity exists in this sketch; front and back finite, ≥ 0, not both 0 (the feature checks the thickness and fails before; a violation is a bug, `assert!`).
- **Postconditions:** profiles as `SketchProfile` guarantees (outer contour counterclockwise first, holes clockwise, loops that do not cross and nest), their segments named `Front(E)`, `Back(E)` or after an end point; the union of their areas is the union of the walls of all contours; sorted by their smallest source.
- **Errors:** those of `Sketch::contours` (among them `Unknown`, `NotAChain`, `BelowMinimumSize`), `PlanarOnly` for a sketch that is not planar, `WallTooThick`, `WallCornerOpen`, `WallReverses`, `BelowMinimumSize` for a piece of the outline.

`SketchContour::wall_loops(front, back)`: preconditions as above; postcondition the invariant of `WallLoop`; errors `WallTooThick`, `WallCornerOpen`, `WallReverses`.

`ThinWall::distances()`: no precondition; returns (f, b) as the table says, also for invalid numbers (the feature checks them).

`ExtrudeFeature::regenerate`, `RevolveFeature::regenerate` and `SweepFeature::regenerate` with `Thin`: the errors of the arm `Solid`, those of `Sketch::walls` as `FeatureError::Sketch`, `ParameterError::LengthNotPositive { length }` for a thickness not above 0. The errors carry names and numbers, never text; the UI chooses the text by the code.

## Costs

For contours of n pieces in all, with c corners, and walls of m ≈ 2n + 2 (open) curves:

- **Offsets:** per piece and side O(1) for a line or an arc; for another curve a fit by `Offsets::curve` (the cost of a fit), once per side.
- **Corners:** one closed-form crossing of two lines or circles per corner and side, at most two candidates each.
- **Arrangement:** O(m log m) for the candidates, one intersection per candidate pair, O(e log e) for the order at the nodes, O(e) for the tracing, for e edges; a wall that does not overlap itself has no crossings besides its joints.
- **Winding:** per area one interior point and a ray against the m curves: O(areas · m); without overlaps there is one area per wall.
- **Profiles:** O(s²) comparisons for the s segments of a wall profile, as for regions.
- **Sweep and booleans:** those of Extrude and Revolve for a profile of about twice as many segments as the region of the same contour.
- **Memory:** the moved pieces and loops, O(m), allocated per regeneration and dropped after the sweep. The regions of a sketch of 50 entities take well under a millisecond (the module of the regions states it); a wall of as many curves runs the same arrangement on about twice as many and adds its offsets, lines and arcs in closed form. That is not measured yet. The sweep and the booleans dominate, as for regions.

## UI

- **Result kind:** the choice of what the feature builds (`RESULT_OPTIONS` in `tool-body.tsx`) gets a third option, `thin`, between Solid and Surface, on the pages of Extrude, Revolve and Sweep, not of Loft. With it the profile field takes regions and curves (as for a surface), the section of the operation is shown (as for a solid), and a section Thin below the extent.
- **Section Thin:** thickness (a `MeasureField` in length units, invalid when the error is `Parameter.LengthNotPositive`), side (a `ChoiceField`: in front, behind, both sides, two sides), and for two sides a second thickness. Switching between in front, behind and both sides keeps the number (for both sides as the total); switching to two sides takes it for both.
- **Defaults:** thickness `DEFAULT_THICKNESS` (2 mm, the default of Thicken, exported by `thicken-feature.tsx` and imported, not repeated), side in front; a new feature builds what it builds today (`newResult`), Thin only when the user chooses it.
- **Not built:** a mark in the 3D view to drag the thickness by (a `FeatureParameter` of its own).
- **Selection:** regions and curves of sketches (`SURFACE_CURVES`), as for a surface; for a Revolve the curve of the axis is not taken into the profile (`selectedProfile` with `taken`).
- **Preview:** the result of the kernel, as every Extrude and Revolve (`ghostPreview`); the UI computes no wall.
- **Registry:** no new feature module; `extrude-feature.tsx`, `revolve-feature.tsx` and `sweep-feature.tsx` show the section; a shared component `ThinSection` lives beside `ProfileSection` in `tool-body.tsx`, and `withResultKind` learns the third kind.
- **i18n keys** (English and German): `toolBody.result.thin`, `toolBody.result.thinTip`, `thin.section`, `thin.thickness`, `thin.secondThickness`, `thin.side`, `thin.side.front`, `thin.side.back`, `thin.side.symmetric`, `thin.side.twoSides`; errors `error.Sketch.WallTooThick` (`{o0}`: the curve), `error.Sketch.WallCornerOpen` (`{o0}`, `{o1}`), `error.Sketch.WallReverses` (`{o0}`, `{o1}`), `error.Parameter.ThinLoft`. The texts of the existing errors (`LengthNotPositive`, `NotAChain`, `BelowMinimumSize`, `PlanarOnly`) serve unchanged.

## Translation of old files

The old feature: `extrude` and `revolve` with `thin: { thickness, side }`, `side` one of `front`, `back`, `both` (default `front`), `thickness` default 0; `thin` absent, `null` or `false` means no thin feature. The old regeneration (`thin_or_regions`) failed with an invalid value for a thickness not above 0, took every chain of the sketch (without the axis entity of a revolve) and offset each by (left, right) = (0, t) for `front`, (t, 0) for `back`, (t/2, t/2) for `both`: **the old front is right of the old direction of travel of a chain**, as here.

| Old | New |
|---|---|
| `extrude` / `revolve` with `thin` | Extrude / Revolve with `ProfileResult::Thin` |
| `thin.side` `front`, `back`, `both` | `ThinWall::Front(t)`, `Back(t)`, `Symmetric(t)`, after the comparison of directions below |
| `thin.thickness` | t; 0 or missing: the old regeneration failed (`after` holds the error), so the feature is suppressed or left out as every failed old feature |
| profile: every chain of the sketch | references to every curve of the sketch that is not construction geometry (`curves` in the translator), for a revolve without the axis entity (`curves(sketch, Some(axis))`) |
| `op: cut` | `ToolOperation::Remove` on every solid; otherwise as the existing translation of `extrude` and `revolve` |
| ends, `dir2`, `mid`, `from`, `flip`, angles | as the existing translation |

**Direction of the chains.** The new direction of a chain (from the end of its entity with the smallest name, counterclockwise for a closed one) need not be the old one (the order of the entities in the old file, reversed in a mirrored sketch). For `both` this does not matter (5 of the 7 files). For `front` and `back` the translator compares, per chain, the old front with the new one and chooses `Front(t)` or `Back(t)` (the U of `tut-channel` and the two lines of `tut-thinCup`, one chain each). Where the chains of one old feature disagree, the feature becomes two: one with the chains whose sides agree, one with the others and the opposite side. Both are built by the existing path of the translation (`swept`, with `settle_tool`), so the second adds to or removes from what the first left, as the old feature did with all its chains at once.

**What the translator needs from the `located` block.** Per thin feature, per chain the old regeneration offset: a point of the chain (its start in the old direction of travel) and the unit vector in space towards its old front there, written by the earlier code base when it locates the file (`located.chains: [{ at: [x, y, z], front: [x, y, z] }]`). The translator finds the new contour through the point, takes its front normal there in space (the frame of the sketch from `located.frame`) and compares them with `side_within`: `Greater` same side, `Less` opposite; `Within` cannot occur for two normals of one curve at one point and fails the translation as a query error. Without this block the translator would have to replay the old chaining (entity order, mirrored sketches): a second implementation of old code that only this translation would use, and against the principle of the plan, by which the earlier code base says where its references resolved to ([fwpart-compatibility.md](fwpart-compatibility.md)).

**Behaviour that differs from the old one, to be checked part by part:**
- Walls of different chains, or of far parts of one chain, that overlap: the old offset failed (`ThinTooThick`); here they unite. An old feature that failed for that reason is suppressed in the translation (its `after`), so nothing changes for old files.
- Convex corners whose continued offsets do not cross, and mitres longer than 1000 times the distance: the old offset fell back to a round corner; here the first fails and the second is a mitre. None of the listed files has such a corner (all are polylines of right angles or single curves).
- Splines: the old offset fitted them and continued them along their tangent; here the continuation follows the circle of the end curvature. Only a spline at a convex corner differs; none of the files has one.

## Tests

### Unit tests

`GeometricAlgorithmsCurveChain::offset_in` (pm-geometric-algorithms), each against closed forms:

- **Normal cases:** a line to both sides; a polyline: the corner points of the offset on the bisectors at distance d / sin(θ/2); an arc and a circle (radius r ± d).
- **Corners:** convex and concave corners of two lines, of a line and an arc, of two arcs; a tangent corner (no crossing); the nearer crossing where a line and a circle cross twice; two crossings at the same distance: `NoCrossing`.
- **Mitre against round:** the inner side of every corner is the same for `Join::Mitre` and `Join::Round`; the outer side differs only by the join.
- **Closed form against the fit:** the offset of a line and of an arc in closed form against `Offsets::curve` of the same curve treated as a general one, within the linear resolution.
- **Failures:** `NotRegular` (an arc with the distance at its radius, within the tolerance and beyond), `Vanishes` (a short middle piece cut back from both sides), `NoCrossing` (an arc and a line whose continuations miss), `Reverses` (a hairpin).

`Sketch::walls` and `SketchContour::wall_loops` (pm-sketch), each against an area in closed form, its loops and their names:

- A line of length L with `Front(t)`: area L·t, a rectangle on the right, its caps named after the end points; `Back(t)` the mirror image; `Symmetric(t)` centred.
- An L of two lines at a right angle: `Symmetric(t)` area t·(L₁ + L₂); `Front(t)` on the outer side t·(L₁ + L₂) + t²; on the inner side t·(L₁ + L₂) − t². A V of two lines at 30° with the wall on its inner side: the area of the trapezoids up to the crossing, nothing beyond the other leg.
- A slot (two lines, two half circles), `Symmetric(t)`: the outer slot minus the inner one, no edges besides the joints of the curves.
- An arc of radius r and angle φ, `Symmetric(t)`: area φ·r·t; the distance on the concave side equal to r and above: `WallTooThick`.
- An annulus π·((r + f)² − (r − b)²); a rectangle frame.
- An open spline: the area of the wall against the integral of its band by quadrature; a spline at a convex corner: the mitre bounded by the circle of its end curvature.
- Union: two parallel lines closer than f + b: one profile; a C whose tips overlap: one profile; an Ω of one spline whose tips come closer than the wall is thick: one profile, its area that of the band counted once; two crossing lines: one cross-shaped profile; a T whose stem ends on the middle of its bar, the wall of the bar on the side of the stem, on the other side and on both: one profile each; walls touching in a point: two profiles.
- Regions: a region and the chain of its entities give the same wall; a region with a hole: fronts away from the region; two neighbouring regions: the wall of the joined outline.
- Failures: `WallCornerOpen`, `WallReverses`, `WallTooThick` (the bottom of a U narrower than its walls), `NotAChain`, `BelowMinimumSize` (a thickness below the minimum size).
- Invariance: the same contour run backwards with front and back exchanged gives the same wall; a mirrored copy of a sketch gives the image of the wall.
- Names: `Front(E)`, `Back(E)` and the point names at open ends, unchanged when the thickness changes.

`Derived::offset` keeps its tests unchanged after it is rebuilt on `offset_in`.

### Feature tests (pm-features)

- `ThinWall::distances` for every variant.
- Extrude thin of a U, blind: volume in closed form; the faces `Side(Front(E))`, `Side(Back(E))`, `Side(P)`, `Start(sources)`, `End(sources)`.
- Every option once against its region counterpart: an Extrude of the wall gives the same solid, within the linear resolution, as an Extrude of the region of a sketch in which the outline of the wall is drawn as entities (two sides, symmetric, up to next, up to face, through all, start offset, oblique direction, draft outward and inward, add, remove, intersect).
- Revolve thin: a cup of two lines from the axis (`tut-thinCup`): the cap on the axis gives no face; the volume by Pappus; a wall crossing the axis fails with `CrossesAxis`.
- Sweep thin: a wall swept along a line gives the solid of the Extrude of the same wall. Loft thin: `ThinLoft`.
- Thickness 0 and negative: `LengthNotPositive`. A Surface Sketch: `PlanarOnly`.
- Regeneration after a change of the thickness keeps every face name.
- File round trip with and without `thin`; an existing file without `thin` reads unchanged.

### Part tests (old files)

The volumes the earlier code base recorded (within 1 %, as `tests/tutorial-parts/expected.json` states them), and the counts, areas and centroids of the snapshot:

| Part | Thin | Expected volume (mm³) |
|---|---|---|
| `tut-channel` | U of three lines, front, 2 | 10023.451332 |
| `tut-arcWall` | arc, both, 2 | 12713.165295 |
| `tut-thinCup` | revolve, two lines, front, 1.5, cap on the axis | 8640.767502 |
| `hole-and-cut-through-a-blend-beside-its-torus-piece-011322` | arc, both, 8, second side | the snapshot of the old part |
| `fillet-mitre-at-a-sharp-third-edge-011322` | arc, both, 8, second side | the snapshot of the old part |
| `chamfer-slot-rim-over-rounds-of-its-size-160552` | cut, line, both, 14 | the snapshot of the old part |
| bug report `2026-10-18-160033-edge-loop-broken` | cut, line, both, 14 | the snapshot of the old part |

## Open points

1. **A piece without an offset (scope, the user's call).** An inner fillet with a radius below the thickness, a step shorter than its cut-backs and the bottom of a U narrower than its walls fail with `WallTooThick`, as Offset Entities and the earlier code base fail. The general rule exists in the kernel for solids ([hollow.md](../hollow.md), "Faces that vanish", built for Hollow): the piece vanishes and its neighbours meet in its place, and where they meet nowhere (the parallel legs of the U) the wall fails. In the plane it would be built once, in `offset_in`, for the wall and for Offset Entities. Question: is it built with the thin feature, or does the wall fail there until a part needs it? Recommended: fail for now. No old file has such a contour, the failure names the curve, and the rule is a change of Offset Entities as well, which is built and signed off.
2. **Branches (the user's call).** Three or more curves at one point fail with `NotAChain`, because `Sketch::contours` chains curves as a surface needs them, and a sheet cannot branch. A wall could: the rule would be the one Offset Entities already has for its chains (a chain ends where its end point belongs to more than two curves), each branch a contour of its own with a cap at the branch point, and the union of section 4 closes the node. Around a T, a cross or a Y the walls of both sides then meet as at the inner side of a corner; where three branches leave within a half plane, the outer side between the two outermost stays notched, because no corner joins them. A wall to one side has a front per branch, by the direction of each. Question: is a thin feature of a branched sketch (a grid of walls) wanted now? Recommended: not now. No old file has one, a grid is drawn today as curves that cross without sharing a point (their walls unite), and the notch needs its own decision.

## Links to add

- `README.md`, the entries Extrude and Revolve: one sentence on the thin feature and a link to this document.
- [extrude-start-draft.md](../extrude-start-draft.md): from the section on drafts to section 5 of this document (a draft acts on a wall as on a region).
- [hollow.md](../hollow.md): from the winding number and from "Faces that vanish" to sections 3, 4 and open point 1 of this document, which use the same rules in the plane.
- [sweep.md](../sweep.md): the profile of a sweep may be a wall (section 5).
- [surface-features.md](../surface-features.md), principle 1 (the dimension of the profile determines the kind of the result): the third kind, the wall of the contours, and a link here.
- [rib.md](rib.md) links here; this document links to it.
