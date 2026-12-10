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

A section is a sketch, as before. As a surface each section is a contour.

| Sections | Matching | Result |
|---|---|---|
| all closed (regions, or one closed chain each) | like the solid: via the centroids of the areas the contours enclose | the side faces of the solid without caps: one sheet for the outer contour, one per chain of holes |
| all open (one open chain each) | ends onto ends, in between like the arcs between two connections (`in_order`): equally many pieces in order, otherwise by the fraction of arc length | one sheet; the side edges at the ends are boundary edges |
| open and closed mixed | | `ParameterError::SectionsOpenAndClosed` |
| several chains in a section of curves, several profiles of regions, or regions and curves in one section | | `ParameterError::SectionNotConnected` |

#### Closed sections (built)

A section is what the profile contains from one sketch: its regions, which form one profile with its holes, or its curves, which form one closed chain. The chain is the loop of the region it encloses (counterclockwise, without holes); the loft reads it like that one. Therefore start, connections, guides and connectors address a closed contour unchanged: as the outer loop of the profile of the section.

| Cell | Name |
|---|---|
| side face | `Side(Entities…)` as for the solid: per section the entity of the piece, plus the pieces of the guides |
| copy of an edge of the first section | `StartEdge(Entity)`: boundary edge where the solid has its cap |
| copy of an edge of the last section | `EndEdge(Entity)` |
| side edges, vertices | implicit |

The operation is `loft_surface` (built as `loft_sheets`, merged with `loft_curves` into one entry once sections of edges came, see below): the loft of the solid without caps, then the splitting of the sheet into bodies by shells (`sheet_bodies`), because the chain of the outer contours and each chain of holes share no edge without caps. `LoftError::Reverses` stays: the side faces must leave the first and the last section toward one side, because from that follows where their front side lies (away from the enclosed area, as for the solid).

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

**Principle 1, what a section is:** one chain of the chosen curves, as a guide already is: the entities of one sketch (as today), or edges joined at their vertices (`World::edge_chains`, as for guides). Entities and edges, or edges of chains that only coincide in space, are not joined.

**Principle 2, how the loft reads a section: over its plane.** Every section has a plane: that of its sketch; for a chain of edges the plane it lies in, and where it lies in none, its best-fit plane (the least squares of its points by length; the plane it lies in where it does). Everything the loft takes of a section it takes of the chain projected onto that plane: the normal and with it the course and whether the section is read backwards (step 2 of the matching), the distance from the plane of the section before (`TooShort`), the area and centroid of a closed loop, the centroid of an open chain, the front side of an open sheet. The side faces run through the chain itself, not through its projection. For a section in a plane the projection is the identity: every loft of sketches stays as it is.

| Case | Plane | Result |
|---|---|---|
| sketch curves, regions | the plane of the sketch | as today |
| a chain of edges in a plane, open or closed | that plane | as a section of sketch curves: a closed chain is read as the loop of the area it bounds (its area and centroid those a planar sheet of it would have), an open one as a profile of curves |
| a chain of edges in no plane, open | its best-fit plane | a profile of curves, read over the plane |
| a chain of edges in no plane, closed | its best-fit plane | a closed profile of curves without a face, its loop area and centroid those of its projection; the sheet of the loft has no cap (a surface loft has none) |
| a straight chain of edges | the plane through the line whose normal is the course at the section (the direction between the centroids of its neighbours) without its part along the line: the plane the course leaves most steeply (D2) | as an open section; a course along the line: `LoftError::SectionAlongLoft` |
| a closed chain that encloses no area over its plane (it folds back onto itself, e.g. a bowtie, or is straight) | | `LoftError::SectionFolds` (new) naming the section: the loop has no side to run around the loft by |
| a closed chain whose projection crosses itself but encloses an area | its best-fit plane | read over the area it encloses; side faces that run through each other fail as every loft does (`LoftError::CrossesItself`) |
| edges of several chains, or edges and entities of a sketch, picked as one section | | each chain is a section of its own, in the order of its first reference (the sections follow the order of the choice, as sketches do) |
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

The tab lists the commands of the features that work with sheets, plus Sketch and Plane, on which they build. Both tabs of features list the commands in groups, separated by a line: sketches (Sketch, 3D Sketch, Surface Sketch), reference geometry (Plane, Point, Helix), shapes (Extrude, Revolve, Sweep, Loft, Hole), boundaries (Planar Surface, meowNURBS), edges (Fillet, Chamfer), modify (Shell, Offset, Extend, Trim, Knit, Thicken), copies (Mirror, Linear Pattern, Circular Pattern, Transform) and combine (Boolean, Delete Face, Delete Body, Split Line). A tab shows the groups that have a feature on it; each feature module names its group, and the groups have one order for both tabs. Which these are, each feature module says itself (`FeatureModule.tabs`: the tabs that carry its commands; a feature that works only with sheets is only on "Surfaces"); it is checked against the kernel:

| Feature | On the tab | With sheets | New on the tab "Surfaces" |
|---|---|---|---|
| Sketch, Plane | yes | basis; a plane also lies on the planar face of a sheet | as on "Features" |
| Extrude, Revolve, Sweep, Loft | yes | build sheets | result "Surface"; the profile takes from the selection regions and curves that no other field takes (axis, path) |
| Mirror | yes | mirrors sheets, but does not unite them with their image (`NotSolid`) | without uniting |
| Boolean | yes | intersects a solid with a sheet, a sheet with a solid and a sheet with a sheet; no union with a sheet (`SheetOperands`) | subtract |
| Trim Surface | only there | trims sheets at bodies or a plane | |
| Extend Surface | only there | pushes boundary edges of sheets outward along their surface | |
| Planar Surface | only there | builds a planar face from closed curves in a plane | |
| Knit | only there | sews sheets together at common boundary edges; closed, a solid results | |
| Offset Surface | only there | builds a sheet at a distance from faces | |
| Thicken | only there | makes a solid of the thickness from a sheet | |
| Delete Face, Delete Body | yes | remove faces and bodies of solids and sheets | as on "Features" |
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

**Delete Body** removes the selected bodies, solids or sheets, with everything that belongs to them. The other bodies stay as they are; a part may be left without a body.

Both pages open with the preview "Full": they only take away, a ghost over the input would have nothing to show. The option "Delete and Patch" closes the hole again with the faces around it; its rule and cases are in [delete-and-patch.md](delete-and-patch.md). Not built is "Delete and Fill" (a new face over the hole).

### Trim Surface

A feature of its own, only on the tab "Surfaces". It builds nothing new: the pieces keep the names of their faces, and the tool stays as it is.

**Rule:** a sheet has no interior; in its place stands the side behind it, away from which its normals point. With this, trimming is the Boolean the kernel already has: of the sheet remains what lies in front of the tool (`Subtract`), or what lies behind it (`Intersect`). No face of the tool goes into the result, because a sheet has no volume it could close.

| Tool | "In front of the tool" (`front`) | "Behind the tool" (`behind`) |
|---|---|---|
| sheet | the pieces on the side toward which its normals point | the pieces on the other side |
| plane (base plane, planar face, plane) | the pieces on the side of its normal | the pieces on the other side |
| solid | the pieces outside | the pieces inside |

The plane is not a case of its own: the feature trims with a planar sheet in it that reaches beyond the box of the target on each side by its diagonal.

What a tool does with the target follows from the same rule:

| Position of the tool relative to the target | Result |
|---|---|
| cuts it from boundary to boundary or in a closed curve | the pieces of the chosen side; if they lie apart, one sheet of the same name per piece |
| ends in the target: its boundary lies in a face, the intersection chain ends there | error `NotDividing`: the target has no side there |
| lies on the target and is smaller than it | error `NotDividing`: what would remain of the target lies in the surface of the tool beyond its boundary |
| does not meet the target, only touches its boundary or lies on the whole target | error `NothingTrimmed`: the sheet would stay whole or go whole |
| target is a solid | error `NotSheet` |

A piece of the target that lies on a sheet as tool counts as for every Boolean: behind the tool where both are oriented the same, in front where they face each other.

**In the kernel:** `boolean` admits a sheet as the tool of a sheet (before `SheetOperands`; the error stays for the union). Whether a sheet as tool divides a sheet is said by the intersection chain that ends in a face; a boundary "in the material" as for the solid does not exist. A sheet target's tool is not imprinted, so a cut edge has no counterpart on it; it keeps what it lies on there (a face of the tool or one of its edges), and the side of a piece follows from that geometry as at every seam. The pieces of the edges of the target that lie on a face of the tool are cut edges of the target too (the faces on either side of such an edge go to different sides of the tool), each keeping that face; a plane through the kink of a bent sheet divides it along the edge of the kink and creates no edge, so the feature takes a boundary that the sheet had no rim at, by the name of the edge, as the sign of a cut. The nearest point of the sheet decides only a region without a cut: beyond the rim of an open tool it says nothing about a side. `FaceAlgorithmsBodyRef::side` reports "no side" for a point in the surface of a sheet beyond its boundary, instead of treating it as a bug. The feature is `TrimSurfaceFeature` with `targets`, `tool` (`Bodies` or `Plane`) and `keep`; whether trimming happened it reads at a new edge among those the Boolean reports.

**On the page** the tool has one field, whatever its kind. A base plane or a plane selected into this field is the tool: the choice "trim at" does not have to be switched beforehand, and the field stays active. A face stands for its body as long as trimming at bodies, and for its plane as soon as trimming at a plane; only for this the choice is needed. A plane can also be selected in the feature tree while a page is open, like a base plane.

**Not built:** the mutual trimming of several surfaces in one step (today: trim individually and join with Knit), a sketch as tool (today: extrude its curves as a surface and trim at that), an edge of the sheet that lies along an edge of the tool (only an edge on a face of the tool is a cut of the sheet; the other stamps nothing, and what the result is there was not tested) and the choice of individual pieces by clicking; whoever does not want one of several pieces of a side deletes it with Delete Body.

### Extend Surface

A feature of its own, only on the tab "Surfaces": it pushes boundary edges of a sheet outward by a distance d.

**Rule: what moves is the boundary of the sheet. The selected edge travels; everything that is already there grows according to its own definition.**

1. **Each face grows on its own surface.** Each surface is defined on its whole natural domain (`domain`); no face arises.
2. **Each edge that ends at an end of the selected edge grows along its own curve.** Its new end is the new vertex. The curve is its definition, not a continuation of its data; nothing is extrapolated.
3. **The selected edge is the only new curve.** It connects the new vertices of its two ends.

Where an edge gets its further piece from:

| Curve of the edge | Its definition | Beyond its end |
|---|---|---|
| line, circle, ellipse | itself | the same curve, only its range grows; exact |
| curve on a surface with a line or a circle in the parameter plane | itself | likewise |
| intersection curve of an edge between two faces | the intersection of their two surfaces | the intersection is traced further from the end of the data and joined to the curve (`FaceAlgorithmsEdgeRef::continuation`, `extended_beyond`), as the blend does at an edge |
| contact curve of a blend | the blend: support surfaces, radius, edge | the blend surface is extended to a larger window (`BlendSurface::extended`), and the contact curve gets the pieces over the new data, joined C2 to the existing ones |
| boundary edge from an intersection on a curved surface, spline | none that reaches beyond its data | error `EdgeEnds` |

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
| a boundary edge, not selected, at an angle | along its curve until it has the distance d from the selected edge | its new end |
| a boundary edge, also selected, in the same face, at an angle | not at all; both travel | the point that has distance d from both (in the plane the mitre) |
| a boundary edge, also selected, connecting smoothly | not at all; both travel | the end of the geodesic from the old vertex perpendicular to the edge, length d |
| an edge, not selected, that connects smoothly | not at all: it cannot grow sideways | the end of this geodesic; it is a new edge, the old vertex stays |
| nothing: the edge is a ring | | none; the new ring is closed |

**The edge in the interior stays shared.** If both faces grow, its new piece is the edge between them. If only one grows, it is its boundary edge; if the other grows later, it is sewn to this piece as far as it reaches, instead of getting a second edge on the same curve. Whether two faces are extended in one feature or one after the other gives the same sewn sheet for the same distance.

**The distance from the selected edge** counts along the geodesics that leave it perpendicularly. Beyond an end of the edge it counts from the path that continues it there with its direction and its geodesic curvature: a straight line runs on straight, a circle as the same circle, and every other curve as the circle of the surface that fits its end. This path is only the measure for the new edge where a neighbor runs away from the edge; no edge grows along it.

**The selected edge travels as a whole.** Its new curve runs between the places of the edge opposite which its two new vertices lie (the foot points), at the distance each has from it; in between the distance changes in proportion to the traversed length of the edge. At a boundary all distances are d, and the new curve is the offset of the edge by d, if needed beyond its ends. Only the new end of an edge in the interior has a different distance, because it grows by its own length: between it and the other end the new edge runs slightly oblique to the offset (for a straight line in the plane as a straight line). For a ring the new curve is closed.

"Smooth" means: the tangents at the vertex deviate by less than shifts a point at distance d by the linear resolution.

Failure, always as an error of the feature, never as a half result:

| Situation | Error |
|---|---|
| the edge lies between two faces | `NotBoundary` |
| an edge that would have to grow has no definition beyond its end: the boundary from an intersection on a curved surface, a spline | `EdgeEnds` with the edge |
| a boundary edge does not reach the distance (it runs alongside the selected edge), or the new vertices of an edge overtake each other (the sides meet before the distance) | `SidesDoNotMeet` |
| the surface ends before the distance: a pole, the fold of a NURBS beyond its knots | `SurfaceEnds` |
| the new edge crosses itself (the distance is larger than the radius of curvature of an edge hollow toward the outside), or the face would lie on itself (once around a periodic surface) | `CrossesItself` |

**Rule: the new boundary covers no place of the surface twice.** A face that grows stays one face: its boundary is afterwards the valid boundary of a piece of its surface. Otherwise the feature declines with `CrossesItself`. It is checked at four places, from early and cheap to complete; the first three are bounds that save work, the rule itself is the last:

| When | What holds | What it catches |
|---|---|---|
| at the corners, before every fit | the moved edge runs between its feet over at most one period of its curve, if it is closed | a neighbor that reaches the distance only after more than one turn around the closed curve: the moved edge would lie over itself |
| on the moved curve | the offset is regular at every sample point, the geodesics have not crossed | a distance beyond the radius of curvature of an edge hollow toward the outside |
| on the planned boundary | each loop goes around each periodic direction of the surface not at all or exactly once; a loop with sides is narrower than the period | a face that would lie on itself after one turn around a periodic surface |
| on the grown faces, before the result counts | the check that runs at the end of every feature, restricted to these faces (`AnalysisWorld::check_faces`): every curve on its surface, every vertex at the ends of its curves, the curves of every loop chained in the parameter plane, no loop on another | every boundary that the check at the end of the feature would have reported as an error of the kernel |

If one of the four fails, the World has the state from before the operation. Not checked is a boundary that crosses itself within one period without one of the four places seeing it: the check at the end of a feature does not intersect the curves of a boundary with each other.


Only this way does extending one after the other give the same as extending in one go. And a free side here always grows until it has the distance d from the selected edge (5.590 in the example), even if an edge in the interior lies at the other end of the edge; there it grows in this case by d along itself.

**Costs:** per end of a selected edge a length on a curve or a few Newton steps with one geodesic each; per selected edge a family of geodesics and a fit, computed once. A geodesic is integrated with step size control (one step where it is straight in the parameter plane; a few dozen over a blend surface). Analytic cases (straight line or circle in a plane, generator or circle of a cylinder) have the new edge in closed form and are optimizations, tested against the general case.

**Status:** all rows of the table "Where an edge gets its further piece from" are built.

- Line, circle and ellipse grow as themselves.
- An edge between two faces whose data stop before the new end grows according to its definition. The edge names it itself (`FaceAlgorithmsEdgeRef::continuation`), and the definition delivers the curve over the longer range (`Continuation::extended`):

  | Curve of the edge | Definition | How the data grow |
  |---|---|---|
  | data of an intersection (`Curve::Nurbs`) | the intersection of the surfaces of its two faces | the intersection is traced further from the end of the data and joined C2 to the data (`IntersectionContinuation`) |
  | contact curve of a blend (curve on the blend surface that lies at both ends of its data in the contact point with a support surface, the surface of the other face) | the blend | the blend surface is extended to the larger window; over the longer range the contact curve has the pieces it had and those over the new data, joined C2 (`ContactContinuation`) |

- The edge, its new piece and a boundary that a previously extended face already has there all get this one curve (`EdgeMut::set_curve`): the pieces of a grown edge carry one curve and merge again into one edge. If an edge grows at both ends, it is extended at the second end from the curve it got at the first; all new boundaries are planned only when every growth is known.
- A boundary edge without a definition beyond its data fails cleanly with `EdgeEnds`.

**The data of a contact curve end where its fit ends.** The fits of the contact curves (on the blend and on the support surface) are bounded with `EndOfData`, like the data of an intersection: beyond that the curve exists only from its definition. So every question that follows a curve beyond its end needs the definition instead of the data:

| Question | Where | Beyond the end of the data |
|---|---|---|
| an edge grows (Extend Surface, the blend beyond a vertex) | `FaceAlgorithmsEdgeRef::extended_beyond` | `Continuation::extended` |
| the kind of contact of a curve with a surface at a point (piercing or touching) | `intersect_surface_knowing`, for an edge `FaceAlgorithmsEdgeRef::intersect_surface` | the curve is traced piece by piece along its continuation (`Continuation::beyond`) until it has left the surface |
| the kind of contact of two curves at a point | `intersect_curve_knowing`, for edges `intersect_edge` and the crossings with the lanes of a face | likewise, for each of the two curves |

Without a continuation a curve ends with its data, and the convention applies as before (piercing or crossing). The continuation is asked only when a contact is traced beyond an end of the data; this also hits edges on intersection curves whose contact at an end of their data was previously decided by the convention. A pocket whose corner lies in the vertex at the end of a contact curve (`bugs/pocket-in-a-side-face-up-to-the-end-of-the-round-along-a-spilled-foot-round`) depends on both contact questions: the contact curve touches the wall of the pocket there and one of its edges.

Limits: the intersection pieces of a running Boolean and the curves of a blend sheet that are not yet edges are traced only as far as their data reach (their caller names no continuation). The crossings of a curve with the lanes of a face know only the continuation of the lanes, not that of the curve.

The reports at which earlier versions failed are regression tests under `kernel/parts/bugs/`: `report-184355` (the intersection edge across a blend travels back into the cutout, the neighbor runs away at one end), `report-184456` (a ring without a closed form; the area grows by length times distance, 47.650255 · 5), `report-192932` (two faces and then the blend between them, extended one after the other: sewn, 29 instead of 35 edges, 24 / 250 / 67 ms instead of 18 / 5,664 / 1,536 ms), `report-202331` (boundaries next to faces that are already extended further: each face is sewn to the boundary the neighbor has there) and `report-202455` (the boundary next to an intersection curve whose data end at the boundary: the edge grows along the further traced intersection). The areas of the last two are recomputed by hand feature by feature (half disc whose diameter travels between two growing circular arcs: h · R · cos(d / R) + R · d with h = R · sin(d / R)). In addition a test extends every boundary edge of every sheet of all part tests individually by 1 and by 5 as a feature: every extension passes the check at the end of the feature or is cleanly declined. In the three reports with the fillet between cylinder and torus (`192932`, `202331`, `202455`) the contact curves grow at both ends beyond their fit on the first extension; since they follow the blend there instead of the continuation of the fit, the areas are smaller by 0.0033 mm² (32,941.0743 instead of 32,941.0776 in the first), the topology is the same.

**Interfaces:** `Surface::path` (a path of constant geodesic curvature with its fanning, the geodesic as a special case), `Offsets` (the points and curves at a distance from a curve on a surface, between two foot points). `OperationsWorld::extend_edges(edges, distance)` plans all new boundaries before it changes the World. The table of the new vertices at the ends of a moved edge is one crate-private function (`moved_end` in the module `extend`) with a signed distance, which the band of a Lip or a Groove uses as well, inward by its width ([lip.md](lip.md)). On a closed curve of an edge that is not chosen (a circle), the new vertex is the point on the edge or on the rest of the turn the edge leaves free beyond its vertex, whichever holds it: the edge shrinks at a reflex corner and grows at a convex one (test `an_arc_at_a_reflex_corner_shrinks_to_the_moved_edge`). The feature `ExtendSurfaceFeature` (token `ExtendSurface`) holds the references to the edges and the distance; in the protocol `FeatureSpec::ExtendSurface { edges, distance }`, in the file `extendSurface`. The errors of the operation come as `Operation.Extend.*` with the edge or the face as object, a distance ≤ 0 as `Parameter.LengthNotPositive`. The page is only on the tab "Surfaces": a field for the edges and the distance; the preview lies as a ghost over the input.

**Not built:** the linear extension (tangent, as a new face), the ends "up to point" and "up to surface", shortening (negative distance), taking along tangentially connecting edges (propagate), a dimension for dragging in the 3D view. A boundary edge from an intersection does not remember the surface that cut it; until it does, it has no definition beyond its end on a curved surface (`EdgeEnds`). Limits in growing a blend:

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
| edge of a body (solid or sheet) | the curve of the edge between its vertices |

Curves from sketch and body may be mixed: a chain may consist of edges of a body and a line of a sketch that closes it. An open sketch alone closes nothing; it counts only together with the edges that close it.

| Situation | Result |
|---|---|
| one closed chain in a plane | one face, one sheet |
| closed chains inside each other | the outer one with those directly inside it as holes; a chain in a hole is a further face |
| closed chains next to each other | one face per chain, one sheet of the same name per face |
| a chain stays open (an end without connection) | error `NotClosed` with the curve at the open end |
| three curves at one point | error `NotAChain`, as for `Sketch::paths` |
| two curves cross or touch or lie on each other, elsewhere than at a common end | error `Crosses` with both; whoever wants the pieces up to the intersection points selects the regions of the sketch |
| a chain encloses no area | error `NoArea` |
| the curves do not lie in one plane | error `NotPlanar` with the first curve beside the plane |
| all curves lie on a straight line, and no selected sketch gives the plane | error `NoPlane`: they do not determine a plane |

**The plane** is the one through the selected curves: its origin in the first point of the first curve, its x axis toward the farthest point of the curves, its normal such that the point that lies farthest beside this line lies on the side of the y axis. If all curves lie in the plane of a selected sketch, it is exactly this one, with several that of the first selected. A sketch alone does not determine the plane: a line lies in many planes, and the chord of an arc closes it in the plane of the arc, regardless of the plane on which its sketch lies. Each curve must lie in the plane within its tolerance (the tolerance of its edge, the linear resolution for the curve of a sketch).

**The ends:** two ends are a corner if they lie within the sum of the tolerances of their curves, at most the largest tolerance a vertex can hold. The vertex gets the distance of the two ends as tolerance.

**The orientation** is told by whoever knows the plane of the face with one side: a sketch in it, otherwise a face at it, otherwise only the curves themselves.

| Selected | Plane | The face points |
|---|---|---|
| all curves lie in the plane of a selected sketch, also together with edges | that of the sketch | along its normal |
| only edges | through the curves | such that its loop runs against the lane of the first selected edge: the new face continues the body there with the same orientation, like a lid |
| edges and curves of sketches that do not lie in the plane of any of the sketches, e.g. an arc and its chord from a sketch on another plane | through the curves | as with edges alone: against the lane of the first selected edge |
| only curves of sketches that do not lie in the plane of any of the sketches, e.g. lines from sketches of two planes | through the curves | along the normal of the plane through the curves |

**The result** is always a new body. The face is not sewn to the bodies whose edges were selected; that is Knit.

**Names:** the body `Body()`, the face `Face(sources of the outer contour)`, each edge `Copy(source)` after the entity of the sketch or the edge of the body it comes from; the vertices are implicit. The edge does not carry the name of the source itself: otherwise two living edges would have the same name.

**In the kernel:** `OperationsWorld::planar_faces(side, loops, curves, name)` gets the loops of the regions (`Sketch::profiles`, already closed, with their corners) and the loose curves, and decides everything before it changes the World: the plane (the first of the planes of the sketches in which all curves lie, otherwise the one through the curves), the chains, the crossings (each pair of curves whose boxes meet, intersected once), the running direction of each loop by the sign of its area and the nesting with rays from points of the inner loop. The last two are geometry of a plane and are in `pm-geometric-algorithms` (`PlanarLoop::signed_area`, `winding`, `probes`); the regions of the sketch take the same functions instead of their own. A curve that provably lies in the plane (`in_plane`) gets its exact curve there, every other one a fit whose deviation goes into the tolerance of the edge. The steps are also the order of the errors: a curve that lies beside the plane at its sample points fails with `NotPlanar` before chains and areas are checked; a loop without area (`NoArea`) is then one that encloses none in its plane.

**Status:** built. The feature `PlanarSurfaceFeature` (token `PlanarSurface`) holds the references of the boundary in the order of selection; in the protocol `FeatureSpec::PlanarSurface { boundary }`, in the file `planarSurface`. It consumes the sketches of its regions and curves. The errors of the operation come as `Operation.Planar.*` with the sources as objects. The page is only on the tab "Surfaces" and has one field for the boundary (regions, curves of sketches, edges); the preview is "Full", because a new body arises. Part tests under `kernel/parts/planar/`: the region of a rectangle, the lid on the rim of four walls, the plate with a hole from curves, the line of a sketch together with three edges; under `kernel/parts/bugs/` the arc at the end of a sweep with its chord from a sketch on another plane.

**Not built:** a single curve that crosses itself is not recognized: each curve is intersected only with the others.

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

A correction to the arrangement came along in building: in stamping, each participant got a vertex at each used group. With two participants that is the same as "everyone involved there"; with more, vertices without edges remained. Now a participant gets a vertex only where an event of the group lies on it.

**Status:** built. The feature `KnitFeature` (token `Knit`) holds the references of the sheets in the order of selection and the result (`KnitResult::Sheet` or `Solid`); in the protocol `FeatureSpec::Knit { bodies, result }`, in the file `knit`. A solid among the selected bodies is `Parameter.NotSheet`; the errors of the operation come as `Operation.Knit.*` with the sheet, the faces or the edges as objects. The page is only on the tab "Surfaces": a field for the surface bodies (each selected via a face) and the choice of the result, which starts with "Surface body": a knit joins surfaces, and the solid is the choice for surfaces that close (it started with "Solid body" until 2026-11-29; bug report 2026-11-28-232058 took the failure of two open surfaces for a knit that cannot knit surfaces, and the text of `NotClosed` now names the other result). Part tests under `kernel/parts/knit/`: walls, bottom and lid as a solid (volume 2000), walls and bottom as a sheet, the same as a solid (fails with `NotClosed`), a bottom over half the base area (the long boundary edges are split: 15 edges, 10 vertices).

**Not planned in this step:** an adjustable tolerance for gaps in imported geometry, the merging of faces on the same surface (`merge_faces_along` exists; the faces keep their names here), several closed shells inside each other (cavity).

### Offset Surface and Thicken

Two features on one operation: the **skin** of a set of connected faces is its offset by a distance d along the normals of the faces (d > 0 toward the front side, d < 0 toward the back). Offset Surface builds a skin as a new sheet; Thicken builds the solid between two skins of a sheet.

**Rule of the skin: the offset keeps the topology and replaces the geometry.**

1. **Each face lies on the offset of its surface,** the surface of the points S(u, v) + d · n(u, v). It has the parameters of the surface, so that a point of the face and its image have the same parameters (up to a fixed shift, e.g. along the axis of a cone).
2. **Each edge lies where the offsets of its faces meet.**
3. **Each vertex lies where its edges meet.**

What does not work out fails; the topology never changes (no face vanishes, none arises).

| Edge | New curve |
|---|---|
| boundary edge (one face) | its image: the curve with the same curve in the parameter plane on the offset of the surface |
| smooth edge between two faces (their normals agree along the edge) | its image; it is the same on both offsets |
| sharp edge | the intersection curve of the two offset surfaces: toward the convex side the faces grow up to it (mitre), toward the concave side they are shortened at it |

"Smooth" means as for extending: the normals deviate by less than shifts a point at distance d by the linear resolution.

| Vertex | New point |
|---|---|
| all its faces have the same normal there (one face, or only smooth edges) | its image P + d · n |
| otherwise | the common point of its new edges: the pair that meets most steeply determines it; every further edge must run through it |

An edge that has to go beyond its old end at its vertex (the boundary edges at the end of a fold toward the convex side) runs on along its curve; the search for the meeting point is that of extending (a reach that grows until the curves meet or one ends).

| Situation | Error |
|---|---|
| the distance reaches a center of curvature of the surface: a cylinder of radius 20 by 25 inward, the focal distance of a free-form surface | `SurfaceEnds` with the face |
| a face or edge would keep no extent or would reverse: the middle of three walls, 20 wide, shortened by 12 from both sides | `Collapses` with the edge |
| the new edges of a vertex do not meet in one point: an edge or face would have to arise there | `VertexSplits` with the vertex |
| two offset surfaces of a sharp edge do not intersect near the edge, or their intersection curve cannot be determined | `EdgeLost` with the edge |

**The offset of a surface:** plane, cylinder, cone, sphere and torus have an offset of the same kind (exact). Every other surface (NURBS, extrusion, sweep, loft, blend) gets a fit: a NURBS with the parameters of the surface that hits S + d · n over the region of the face in the parameter plane (enlarged by the reach) within the accuracy of a fit; its deviation goes into the tolerance of the edges. This is the general case, the analytic ones are optimizations and are tested against it.

**Rule of Thicken: the solid between two skins of a sheet,** the skin by +`front` and the one by −`behind` (a skin by 0 is the sheet itself), **closed by one side face per boundary edge:** the ruled surface that the normal of the face sweeps along the edge, C(t) + s · n(t).

| Where | What arises |
|---|---|
| face of the sheet | two faces, one per skin; the back one is oriented reversed. For a skin by 0 it is the face of the sheet itself under its name |
| boundary edge | one side face between its two images |
| vertex of the boundary | an edge between its two images: the segment between them. It lies on both adjacent side faces, otherwise the thicken fails (`SidesDoNotClose`) |
| edge in the interior, vertex in the interior | nothing of their own: they occur in both skins |

Side faces that lie next to each other on one surface (the two ends of a fold in a plane) merge as for every feature (`merge_faces_along`).

**The side face** is in the general case a fit of the ruled surface. Optimizations, each measured against the ruled surface and taken only if it hits it: the plane (a straight line on a planar face; a circle or a generator of a cylinder), the extrusion of the edge along the normal (every edge of a planar face) and the surface of revolution (a circle with which the normal turns: cone, cylinder, plane).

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

An edge stored as smooth counts as smooth; otherwise the normals at five places of the edge decide. Where a fold meets the boundary obliquely, the images of the two boundary edges meet the new fold at two different places: an edge arises there, just as for four faces at a vertex whose offsets have no common point; the rule is in [hollow.md](hollow.md#vertices-that-split). Thicken still fails at such a corner with `VertexSplits`. The skin offsets a loft that runs straight on beyond the region of the face ([hollow.md](hollow.md#extension-of-the-loft)).

**Status Offset Surface:** built. The feature `OffsetSurfaceFeature` (token `OffsetSurface`) holds the references of the faces (of sheets or solids), the distance (> 0) and `flip` (behind the faces instead of on their front side); in the protocol `FeatureSpec::OffsetSurface { faces, distance, flip }`, in the file `offsetSurface`. Faces without a common edge become separate sheets, one per connected piece; each is called `Body()`, each face `Face(source)`; edges and vertices get their names at the end of the feature. Errors: `Parameter.LengthNotPositive` and `Operation.Offset.{SurfaceEnds, Collapses, VertexSplits, EdgeLost}` with the face, the edge or the vertex. The page is only on the tab "Surfaces": a field for the faces, the distance and the direction. Part tests under `kernel/parts/offset/`: the six faces of a block of 20 × 10 × 10 by 2 outward (a box of 24 × 14 × 14, 1736 mm²) and inward (16 × 6 × 6, 456 mm²), by 6 inward (`Collapses`), the four walls of an open box outward (760 mm²) and inward (440 mm²).

**In the kernel (Thicken):** `OperationsWorld::thicken(sheet, front, behind, name)` plans both skins and every side face before it changes the World. Then it builds the skins (a skin by 0 is the sheet itself), turns the back layer around (`reverse_shell`), puts all faces into a new solid with the name of the sheet and inserts per boundary edge the side face and per vertex of the boundary the segment between its two images. The sheet and the bodies of the skins disappear.

The side face of a boundary edge is the first candidate on which the two images of the edge and the segments at its vertices lie within the tolerance and which hits the ruled surface C(t) + s · n(t) at 5 × 5 places:

| Candidate | When it is the ruled surface |
|---|---|
| the plane through the tangent of the edge and the normal at its middle | a straight line on a planar face; a circle or a generator of a cylinder; a meridian of a sphere |
| the cylinder or the cone about the axis of a circle | the normal runs along the axis (the boundary of a planar disc) or turns inclined with the circle (a circle of latitude of a sphere or a cone) |
| the extrusion of the edge along the normal | the normal is the same along the edge: every edge of a planar face |
| the fit of the ruled surface | always; the general case |

If the images lie on a candidate but the segment at a vertex lies on none, that is `SidesDoNotClose` with the vertex; if no candidate carries the images, or the boundary edge starts and ends at the same vertex, `SideFails` with the edge. The errors of a skin come as those of the thicken. The side faces that lie next to each other on one surface are merged by the feature after the operation (`merge_faces_along` along the segments at the vertices).

**Status Thicken:** built. The feature `ThickenFeature` (token `Thicken`) holds the references of the sheets, the thickness (> 0) and the side (`ThickenSide::Front`, `Behind`, `Both`); in the protocol `FeatureSpec::Thicken { bodies, thickness, side }`, in the file `thicken`. The solid carries the name of its sheet; the faces on a new skin are called `Front(source)` and `Back(source)`, the side faces `Side(boundary edge)`. Errors: `Parameter.LengthNotPositive`, `Parameter.NotSheet` and `Operation.Thicken.{SurfaceEnds, Collapses, VertexSplits, EdgeLost, SidesDoNotClose, SideFails}`. The page is only on the tab "Surfaces": a field for the surface bodies (each selected via a face), the thickness and the side. Part tests under `kernel/parts/thicken/`: the four walls of an open box by 2 in front (1360 mm³), behind (1040 mm³) and on both sides (2400 mm³), ten faces each, and by 6 behind (`Collapses`). The tests of the operation recompute the two walls at a right angle from the observation below (3870, 3330 and 7200 mm³, eight faces), a tube, a disc and a piece of a sphere.

**Not built:** an offset that changes the topology (a face vanishes, an edge arises at a vertex), curved edges between two side faces at the end of a fold, the offset of a whole solid (shell) and uniting the thicken with existing solids (the Boolean exists for that).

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
- The profile of a feature is resolved at one place per sketch (`resolve_profiles`): one group for a profile that is swept, one per section for the loft.

A deviation from the signed-off draft: there `Surface { curves }` stood next to the regions of the feature. But two lists lose the order in which regions and curves were selected, and the loft reads it as the order of its sections. Built is therefore one list `profile` and `Surface` without data (see section 3).

## Not in this rebuild

- Cut With Surface: a feature of its own on this basis. Planar Surface, Knit, Offset Surface and Thicken are built (see above).
- Ends of an extrude that trim a sheet (see table).
- A vertex on the axis between two edges next to the axis: would need one vertex per fan of faces.
- STEP export of sheets (`StepWriteError::NotSolid` stays).
- A loft between curves that lie in one plane (`TooShort`): the course of the loft leaves the plane of each section, as for the solid.
- A loft through closed chains of curves without an area as reference, e.g. mixed with open ones (`SectionsOpenAndClosed`).
