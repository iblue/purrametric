# Lip and Groove

**Status: built** (the corrections made while building it are listed in [As built](#as-built)). This document specifies the feature Lip/Groove (in the earlier code base `lip` with `kind: lip | groove`): a band of a rim Face along a chain of its Edges is raised (a lip) or sunk (a groove), so that two halves of a housing mate. It gives the goal, the principle, the tables of cases, the feature, the algorithm, the contracts, the costs, the UI, the translation of old files, the tests and what is open. What it shares with Pipe Cut, and why neither is a Boolean with a swept tool, is in [edge-sweeps.md](edge-sweeps.md). The local face operation it builds on is specified in [local-face-operations.md](local-face-operations.md) and [hollow.md](hollow.md), the rule for the ends of a moved Edge in [surface-features.md](surface-features.md) (Extend Surface). How the code is documented is in [writing-docs.md](writing-docs.md).

## Goal

A solid with a rim: usually the ring a Hollow leaves at its opening. The user picks Edges of the rim (usually its inner Edges) and the rim Faces. Lip: the band of width w beside the chain rises by h. Groove: the band sinks by h. In the old part files one half of a housing carries the lip and the other the groove: `js-handle-right` and `js-handle-left` (groove w 1.1, h 2.1 on 2 Edges), `js-handle-cover` (lip w 1, h 2), `hair-dryer-shell-right` (groove w 1.1, h 1.1 on 14 Edges, walls with rounds), `hair-dryer-shell-left` and the fixture `shell-lofted-handle-widened-133134` (lip w 1, h 1 on 12 Edges), and two bug reports of the earlier code base without rim Faces (`faces: []`), each with a lip w 1 h 2 and a groove w 2 h 1 on one Edge. The same parts are inserted into the assemblies `js-joystick` and `hair-dryer-housing`.

## Principle

**The lip is the local face operation in which the band moves on steps along its normal by +h (lip, out of the material) or by −h (groove, into it), and every other Face stays where it is: Move Face of the band on steps. On steps, the band extruded along its normal by h is added to the solid (lip) or taken away from it (groove), and the Faces beside the band keep their place and size wherever a side of that extrusion bounds the result.** The band is the part of the rim Faces between the chain and the curve at the distance w from it, measured across the Surface of the rim along the geodesics that leave the chain perpendicularly (on a Plane the distance in the plane). At an open end of the chain it ends on the Curve of the Edge that joins the chain there.

The feature takes two steps, and each follows a rule the kernel already has:

1. **The band.** The rim Faces are split along the curve at distance w from the chain, the offset of the chain across the Surface of the rim (`Offsets`). Its ends and corners are the new Vertices of the table by which Extend Surface moves an Edge across its Face (`extend_edges`): the same rows, here inward by w instead of outward.
2. **The move.** The local face operation with the image "offset by ±h on steps" for the Faces of the band and the identity for every other Face ([local-face-operations.md](local-face-operations.md), its rule of [an image on steps](local-face-operations.md#an-image-on-steps); [move-face.md](move-face.md)), as Move Face calls it (`OperationsWorld::local_operation`). Its rules decide everything else, also what becomes of a blend beside the band: it is taken out, and built again on the result. Every Face lies on its image Surface, so the band becomes the top of the lip or the floor of the groove. An Edge between the band and a Face at rest gets a step Face along the normal where that step bounds the result: the outer side of the lip or the outer wall of the groove, and the inner side of the lip beside a wall that falls away from the rim. Where the step would lie on the wall itself or in the material that stays, the wall meets the image of the band as without steps: a wall rising over a lip ends at its top, a wall falling away beside a groove is cut down to its floor. A step in the plane of a wall it continues (a wall along the normal falling away from a lip, rising beside a groove) is one Face with that wall.

Lip and groove differ only by the sign of the distance: the lip is the solid united with the band extruded along its normal, the groove the solid less it, as the earlier code base built them. Nothing is placed onto the Body, so no Face lies on another and no margin is needed: a groove beside a sharp wall is open towards it because the wall is cut down, not because a tool reaches past it.

Chains on several solids are worked per solid, each with its own band and its own move, as Draft and Move Face work per Body; all are planned before the first is changed.

### The boundary of the band

The band of a chain is bounded by the chain, by the offset of each Edge of the chain at w, and at each open end of the chain by an end curve. Corners and ends follow from what joins the chain at its Vertex in the boundary of the rim, in the order of the table of Extend Surface:

| What joins the chain at a Vertex | The boundary of the band there | The new Vertex | Row of Extend Surface |
|---|---|---|---|
| a chosen Edge that continues it smoothly (the joint rule of the Vertex) | the offsets of both join | the end of the geodesic that leaves the Vertex perpendicularly, after w | "a chosen boundary edge that continues it smoothly" |
| a chosen Edge at an angle (a corner of the chain) | the offsets of both, continued along the paths of their Edges where they do not reach each other, meet: a mitre | the point at distance w from both | "a chosen boundary edge of the same face, at an angle" |
| an Edge not chosen, at an angle | the band ends on the Curve of that Edge: on the Edge itself where the rim lies on the band's side of it (a convex corner of the rim), on its continuation across the rim where the rim lies beyond it (a reflex corner) | the point of that Curve at distance w from the chain | "a boundary edge that is not chosen, at an angle" |
| an Edge not chosen, at a convex corner, that ends nearer to the chain than w (a short flank of a cut-out) | that Edge whole and the boundary of the rim beyond it, up to the first Edge that reaches w | the point of the boundary at distance w from the chain | none: a moved Edge of Extend Surface ends on its neighbour |
| an Edge not chosen that continues it smoothly | a square end: the perpendicular geodesic from the Vertex | the end of that geodesic, after w | "an edge that continues it smoothly and is not chosen" |
| nothing: a ring Edge, or a chain that runs around a whole Loop | the offset closes | none | "nothing: a ring edge" |

The Curve of an Edge goes on beyond its Vertex by its own definition (`GeometricAlgorithmsCurve::continued_pcurve`): a Line or a Circle as it is, a Curve whose data end at the Vertex (a fitted Curve, the data of an intersection) not at all, which is `EndNotFound`. Going on along the intersection of the Surfaces of its Faces, or along a round, is not built: the rims of the old parts are met by planar walls. On a closed Curve (a Circle), the point at the distance is the one on the Edge or on the rest of the turn the Edge leaves free beyond its Vertex, whichever holds it: on the Edge at a convex corner, beyond the Vertex at a reflex one; the table of Extend Surface took every point as beyond the Vertex before, which made the end of the band at a convex corner, and the end of a moved Edge of Extend Surface at a reflex corner, a turn too long. For the usual rim, a Plane met by walls, the continuation of the neighbouring Edge is the line where the plane of the rim meets the neighbouring wall: the end of the lip is flush with that wall. The earlier code base ended its lips on the neighbouring Edges in the same way.

The row "an edge between two faces of the sheet" of Extend Surface has no counterpart here: rim Faces on one Surface form one region of the rim, and an Edge between two of them is not where the band ends; the band passes it (next table).

### The band against the rest of the rim

| Relation | Result |
|---|---|
| the offset lies apart from the rest of the boundary of the rim region, beyond the tolerance, along its whole length | it is imprinted: the band is a piece of the rim |
| the offset lies on whole Edges of the boundary (within the tolerance along their whole length) | those Edges bound the band, nothing is imprinted there (the band reaches the outer Edge of the rim: w equal to the width of the rim) |
| the offset crosses the boundary, touches it in a point, or lies on a part of an Edge only | `BandError::TooWide` with the chain Edge and the Edge it meets |
| the boundary beyond an open end of the chain comes back to the chain, to another chain, or to the other side of the chain before it reaches w | `TooWide` with the chain Edge and the Edge that joins the chain, the Edge of the other chain, or the Edge at which it turns |
| the bands of two chains overlap | the band is their union (the part of the rim within w of any chain): the new curves of different chains are cut where they cross or where one ends on the other, and a new Edge with the band on both sides bounds nothing ([open point](#open-points), decided) |
| two new curves of one chain meet away from a point both end at, or two new curves touch or coincide | `TooWide` with both chain Edges |
| w reaches a centre of geodesic curvature of a chain Edge on the band's side (a round of the rim narrower than w towards the band), or the Surface ends before w | `TooWide` with the chain Edge (`OffsetError::NotRegular` and `SurfaceEnds` of the offset) |
| the band crosses an Edge between two rim Faces on one Surface | the Edge is split where the offset crosses it; both pieces of the band move |
| the band reaches an Edge between two rim Faces on different Surfaces | `BandError::LeavesSurface` with that Edge: the distance across Faces of different Surfaces is not measured (open point 3) |
| a Loop of the rim (a hole) lies inside the band, apart from the offset | it stays in the band: its walls continue through the lip, or are cut down for the groove |

### What the move makes of the band

| Edge of the band | Lip (+h) | Groove (−h) | Name of the new Face |
|---|---|---|---|
| chain Edge, sharp, convex (a wall falling away from the rim), the wall along the normal | a step in the plane of the wall continues it up to the top, one Face with it: the inner side of the lip | the wall is cut down to the floor: the groove is open towards it (a rebate) | `Merged` of the wall and `Inner(chain Edge)` for the lip; none for the groove: the wall keeps its name |
| chain Edge, sharp, convex, the wall leaning under the band (a drafted inner wall) | a step along the normal stands on the chain Edge: the inner side of the lip; the wall keeps its place and size | the wall is cut down to the floor | `Inner(chain Edge)` for the step of the lip |
| chain Edge, sharp, convex, the wall leaning away from the band | a step along the normal: the inner side of the lip | a step along the normal: the inner wall of the groove; the wall below keeps its place | `Inner(chain Edge)` |
| chain Edge, sharp, concave (a wall rising above the rim), the wall along the normal or leaning over the band | the wall shrinks to the top: the lip fills the corner | a step along the normal: the inner wall of the groove; beside a wall along the normal it lies in the plane of the wall, one Face with it: the wall continues down to the floor | none for the lip; `Inner(chain Edge)` for the groove, `Merged` with a wall along the normal |
| chain Edge, sharp, concave, the wall leaning away from the band | a step along the normal: the inner side of the lip; the wall keeps its place | a step along the normal | `Inner(chain Edge)` |
| chain Edge at a blend between rim and wall (a round or a chamfer the solid records) | the blend is taken out, the wall continues on its own Surface up to the top, and the blend is built again between the top and the wall | the same down to the floor: the blend is built again between the floor and the wall | none: the blend keeps its name |
| chain Edge, smooth, to a Face that is no blend | a step standing on the chain Edge: the inner side of the lip | a step: the inner wall of the groove | `Inner(chain Edge)` |
| offset inside the rim (smooth: the band and the rest of the rim lie on one Surface) | a step: the outer side of the lip | a step: the outer wall of the groove | `Side(chain Edge)` |
| offset on whole Edges of the rim's boundary, sharp | as the chain Edge, sharp, by the lean of the outer wall: along the normal a step in its plane continues it up to the top, one Face with it; otherwise a step along the normal where it bounds the result | as the chain Edge, sharp: along the normal the outer wall is cut down, and the groove is open outward; otherwise a step along the normal where it bounds the result | `Side(chain Edge)` for a step, `Merged` with the wall where it lies in its plane; none where the wall is cut |
| offset on whole Edges of the rim's boundary, smooth, to a Face that is no blend | a step on that Edge | a step on that Edge | `Side(chain Edge)` |
| a step at any other Edge of the band (an Edge between a rim Face and a Face beside it that joins it smoothly) | a step | a step | `Side(that Edge)`, as Move Face names it |
| end on an Edge not chosen, at a convex corner of the rim (on the Edge itself) | beside a neighbouring wall along the normal a step in its plane, one Face with it: the end of the lip is flush with the wall; a leaning wall, as the chain Edge, sharp | the neighbouring wall along the normal is cut down: the groove runs out through it; a leaning wall, as the chain Edge, sharp | `Side(Edge)` for a step, `Merged` with the wall where it lies in its plane; none where the wall is cut |
| end on the continuation of an Edge not chosen, at a reflex corner (inside the rim) | a step on the continuation: the end of the lip, flush with the plane of the neighbouring wall where that wall stands along the normal | a step: the end wall of the groove; where the neighbouring wall stands along the normal, the step lies in its plane and faces as it does, and the two are one Face: the wall continues down to the floor | `End(neighbouring Edge)`; merged with the wall `Merged` of both names |
| square end at a smooth Edge not chosen | a step on the perpendicular geodesic | a step | `End(neighbouring Edge)` |
| the band itself | the offset of the band: the top of the lip | the floor of the groove | `Offset(rim Face)` |

A step is the ruled Surface between the two images of its Edge, at a Face at rest between the Edge itself and its image on the band; on a rim the band is moved along its normal, so the step stands along that normal. The feature tells the cells of the move apart by their IDs and its record of the band: a step at a chain Edge is `Inner`, at an Edge of the band that comes from `BandEdge::Offset(chain Edge)` `Side(chain Edge)`, at one that comes from `BandEdge::End(Edge)` `End(Edge)`.

**The Vertices** follow the rules of the skin for Vertices at steps and at sharp Edges ([hollow.md](hollow.md)):

| Vertex | Faces around it | By the rule | In the skin today |
|---|---|---|---|
| a corner of the chain on the rim's boundary | the band and two walls | the point at the three distances (±h, 0, 0); where the two walls are tangent, where the image of their smooth Edge reaches the band | covered |
| a corner or a smooth joint of the offset inside the rim | the band and the rest, two step Edges | two points, V and V ± h · n; the line between them is the one Edge of both step Faces | covered (the mitre of two steps) |
| the end of the band on an Edge not chosen, at a convex corner | the band, the rest, the neighbouring wall | the Vertex of a step, a wall and a floor | covered |
| the Vertex of the chain at an end inside the rim (a reflex corner, a square end) | the band, the wall beside the chain, the wall beside the Edge not chosen, the rest | two points, V and V ± h · n. The Edge between the two walls ends at the first of them along its curve; the line from there to the second is an Edge of the end step and of the wall whose corner ends at the second: for a lip the wall beside the chain, which grows, for a groove the other wall | built (`step_vertex_plan`, see [what the lip needs of the skin](#what-the-lip-needs-of-the-skin)) |

### What the move refuses

| Case | Error of the operation |
|---|---|
| a wall's Surface ends before the height of the lip (a NURBS wall that cannot be continued beyond its data) | `SkinError::SurfaceEnds` with the wall |
| the lip runs into another part of the solid (a rim under an overhang) | by the rule it is united; the skin fails with `SkinError::Crosses` ([local-face-operations.md](local-face-operations.md#what-the-rule-gives-and-the-skin-does-not-build)) |
| the groove is deeper than the material under the band | `Crosses`, `Collapses` or `LoopsPass` with the Faces that show it |
| a step does not close | `SkinError::Steps` with the Edge |

## Feature definition

`LipFeature` in `pm-features` (module `lip`), a variant `Feature::Lip`, with the header of every feature and:

| Parameter | Type | Range, unit | Meaning |
|---|---|---|---|
| `kind` | `LipKind::{Lip, Groove}` | | raise or sink the band |
| `rim` | `Vec<Reference>` to Faces | at least one | the Faces the band lies on |
| `edges` | `Vec<Reference>` to Edges | at least one | the Edges of the chain, each an Edge of exactly one rim Face |
| `width` | `f64` | > 0, mm | w, measured across the rim from the chain |
| `height` | `f64` | > 0, mm | h, the height of the lip or the depth of the groove |
| `propagate` | `bool` | default true | each chosen Edge continues along the boundary of its rim region through every Vertex where the next Edge continues it smoothly |

- **References:** `rim` and `edges` resolve in the state before the feature, to Faces and Edges of solids. The rim Faces are required: they decide on which side of an Edge the band lies, and inferring them (the planar Face beside an Edge, as the earlier code base did where none was given) would be a rule for planar rims only. The translator applies that rule for old files without them.
- **Naming:** one new feature token `Lip` for both kinds, appended at the end of `Token` (the next free value when it is built), labelled "Lip/Groove": the name of a feature is drawn once at its creation, while its kind can change later, so a token per kind would leave a "Groove" that is a lip. The Body keeps its name; the new Faces are named as in the [table](#what-the-move-makes-of-the-band) with the existing role tokens `Offset`, `Side`, `Inner` and `End`; every other Face keeps its name, also a wall that grows or shrinks and the rest of the rim. Edges and Vertices are named by the namer.
- **Regeneration:** resolve, check, per solid two operations (the band, the move), the namer at the end. The solid of the move replaces the Body.
- **Suppression and rollback:** as every feature.
- **File format:** `FeatureSpec::Lip` with the references of the file, as for every feature (`pm-api`, `file.rs`).

`width` and `height` are numbers an expression drives ([variables.md](variables.md)): `FeatureParameter::Width` (new) and `FeatureParameter::Height`, both lengths, listed by `Feature::parameters` and in the `numbers` of the page. The translator drives them by the expression of an old file.

## Algorithm

### Feature

1. Resolve `rim` and `edges`. Empty `edges`: `ParameterError::NoEdges`; empty `rim`: `ParameterError::NoRimFaces`. Check `width` and `height`: `LengthNotPositive`. A Face or an Edge of a sheet: `NotSolid`. Group the references by their solid; a solid with rim Faces but no chosen Edge keeps its shape.
2. Per solid `operation(OperationKind::SplitBand, |world| world.split_band(&rim, &edges, propagate, width))` gives the `Band`: the Faces of the band and, per new Edge, what it came from. All bands are split before the first solid is moved; the feature works on its own version of the World, so a failure leaves nothing behind.
3. Per solid `operation(OperationKind::OffsetSolid, |world| world.local_operation(body, &band.faces, image, name))`, the local face operation Move Face calls, which takes the blends beside the band out and builds them again, with `image(face)` = `FaceImage::offset(+h).on_steps()` for a Face of the band and a lip, `FaceImage::offset(−h).on_steps()` for a groove, `FaceImage::identity()` otherwise; `name` maps the cells by their IDs: the Body to its name, the image of a band Face to `Offset(rim Face)`, a step at an Edge the band created from a chain Edge to `Side(chain Edge)`, at a chain Edge itself to `Inner(chain Edge)`, at an end Edge to `End(neighbouring Edge)`, at any other Edge to `Side(Edge)`, every other Face to its own name. Its errors are those of Move Face (`OperationError::Skin`, `OperationError::Boolean`, `OperationError::Rebuild`), with the objects they name.
4. The old Body is removed; the first solid of the result takes its name, further solids are pieces of it.

### Operation: the band

`OperationsWorld::split_band(faces, edges, propagate, width) -> Result<Band, BandError>` in `pm-operations`, module `band`. It is an operation of its own because splitting Faces along the curve at a distance from some of their Edges is not particular to the lip.

1. **Regions.** The Faces are grouped into regions: Faces joined across an Edge between two of them whose Surfaces are equal, so that they have one parameter plane in which the distance is measured. The boundary Loops of a region are its Loops without the Edges between its Faces.
2. **Chains.** Every chosen Edge bounds exactly one of the Faces (else `EdgeNotOnFaces`). With `propagate`, it continues along the boundary Loop of its region at each end through every Vertex where the next Edge of that Loop joins it smoothly (`FaceAlgorithmsVertexRef::joint`). This is a run along one Loop, not the tangent chain of an Edge (`FaceAlgorithmsEdgeRef::tangent_chain`, which follows the one tangent continuation among all Edges of a Vertex and ends where two branch): a band cannot leave the boundary of its rim. The chains are the maximal runs of consecutive chosen and propagated Edges along a Loop; a run around a whole Loop is closed.
3. **New Vertices.** By the table of [the boundary of the band](#the-boundary-of-the-band), with the function lifted out of `extend_edges` (below).
4. **Curves.** Per chain Edge the offset between its two new Vertices at distance w (`Offsets::curve` with one distance, exact where its table allows: a Line on a Plane moved, a Circle on a Plane concentric); per end the piece of the neighbouring Edge (split there), the piece of its continuation, or the perpendicular geodesic (`GeometricAlgorithmsSurface::geodesic_curve`).
5. **Checks.** Each new curve against the boundary Loops of its region and against the new curves of the other chains, in the parameter plane of the Surface (`GeometricAlgorithmsPCurve::intersect_pcurve`), and lying on a boundary Edge (`GeometricAlgorithmsCurve::max_distance_to_piece`), three-valued by the table of [the band against the rest of the rim](#the-band-against-the-rest-of-the-rim). Nothing is changed before every check has passed.
6. **Imprinting.** `split_edges` at the new Vertices on existing Edges (the neighbouring Edges, the Edges between rim Faces the offset crosses), then `imprint_face` per Face with the new Edges in it.
7. **The result.** `Band { faces, chain, sources }`: the pieces between the chains and their offsets, the chain Edges (chosen and propagated), and per Edge of the boundary of the band that is no chain Edge and no piece of an Edge not chosen its source, `BandEdge::Offset(chain Edge)` (a new Edge, or an Edge of the Faces the offset lies on) or `BandEdge::End(neighbouring Edge)`. Every check runs on a plan; a failure while the World is changed restores it.

### Tolerances

| Comparison | Function | Tolerance |
|---|---|---|
| two Edges joined smoothly at a Vertex (propagation, the rows of the table) | `FaceAlgorithmsVertexRef::joint` | the tolerance of the Vertex (angle times lever) |
| a new curve against an Edge of the boundary or another new curve | `intersect_pcurve`, then the distance of the meeting points | the sum of the deviation of the new curve (returned by `Offsets::curve`) and the tolerance of the Edge, at least `LINEAR_RESOLUTION` (`larger_tolerance`), converted into the parameter plane by the caller as `intersect_pcurve` asks; `Within` along a whole Edge is "on it", `Within` anywhere else is a touch, which is `TooWide` |
| everything in the move | the skin's own | the skin's own |

### Reused functions

`Offsets`, `GeometricAlgorithmsPCurve::offsets_on`, `GeometricAlgorithmsSurface::geodesic_curve`, `GeometricAlgorithmsCurve::continued_pcurve`, `FaceAlgorithmsVertexRef::joint`, `GeometricAlgorithmsPCurve::intersect_pcurve`, `GeometricAlgorithmsCurve::max_distance_to_piece`, `OperationsWorld::split_edges`, `OperationsWorld::imprint_face`, `OperationsWorld::local_operation` with its images, the namer of `pm-features`.

### New functions and changes

| Crate | Function or change | What it does |
|---|---|---|
| `pm-operations`, module `extend` | the new Vertices of a moved Edge lifted into a function (`moved_end`, crate-private) that `extend_edges` and `split_band` both call, with a signed distance, and the curve of a new Edge along a curve of the parameter plane (`edge_curve`); the point on a closed neighbour taken on the Edge or beyond its Vertex, whichever holds it | one table, one implementation; `extend_edges` keeps its row for an Edge between two Faces of the sheet, which `split_band` never asks |
| `pm-topology` | `BodyCopy::edges`: the copy of every Edge | the skin of a decomposed piece names a step by the Edge of the solid it copies |
| `pm-operations` | `OperationsWorld::split_band`, `Band`, `BandEdge`, `BandError` | the band above |
| `pm-operations`, module `skin` | the three changes of the next section | the Vertices at the ends of a band, a lip that cuts another Face, the names of its cells |
| `pm-features` | `LipFeature`, `LipKind`, `OperationKind::SplitBand`, `OperationError::Band(BandError)`, `ParameterError::{NoEdges, NoRimFaces}`, `FeatureParameter::Width`; the resolution of a list of Edges (`Regeneration::resolve_edges`) lifted out of Extend Surface | the feature |
| `pm-naming` | `Token::Lip` | the feature token |
| `pm-protocol`, `pm-api` | `FeatureSpec::Lip`, `LipKind`, `FeatureParameter::Width` | the messages and the file format |
| `pm-fwpart` | `Builder::lip` in the translator | see [Translation](#translation-of-old-files) |

`NoEdges`, `Regeneration::resolve_edges` and, in the UI, `selectedSolidEdges` (the Edges of solids among the selection, for a new feature) are shared with Pipe Cut ([pipe-cut.md](pipe-cut.md)).

### What the lip needs of the skin

Beyond the changes every local face operation brings ([local-face-operations.md](local-face-operations.md#new-or-changed)):

1. **The rule of steps at a Vertex where an Edge between two Faces without a step ends.** Built in `step_vertex_plan` as read below, for every operation on the skin; the existing tests of Hollow, Offset Surface, Thicken, Move Face and Draft are unchanged by it. The rule exists ([hollow.md](hollow.md), Steps): an Edge ends where it meets the image of a step on one of its Faces, otherwise where it meets its neighbours; where the two Edges of a corner of a Face end at different points, the line between them is an Edge of that Face and of the step Face. `step_vertex_plan` takes the points only of the corners that have a step Edge, and fails with `VertexSplits` where an Edge has no such corner at either of its Faces. That holds for the Vertices of a Hollow (a step, a wall and a floor: three Faces). At the end of a band inside the rim four Faces meet, and the Edge between the two walls has no step at either. The rule read for it: every corner has its point (`corner_point`); an Edge whose two corners end at different points ends at the first of them along its curve, and the line to the second is an Edge of the Face whose corner ends there and of the step Face that the line closes. Where both corners of every Edge end at one point, the reading is today's. Without this change every lip on an open chain that ends inside its rim fails; closed chains and ends on an Edge of the rim's boundary are covered by the code as it is (read, not run).
2. **A step Face that cuts another Face fails with `Crosses`, naming the step by its Edge.** Built with Move Face, before this feature; a test of the band reaches it. It ended in a panic ([local-face-operations.md](local-face-operations.md#found-in-the-kernel), item 1). The sides of a lip are step Faces.
3. **`SkinCell::Face` and `SkinCell::Step` carry the ID of the Face or Edge besides its name.** Built: `SkinCell::Face(FaceId, &Name)`, `SkinCell::Step(EdgeId, Option<&Name>)`; a piece of a decomposed solid maps its IDs back to those of the solid. A caller that split Faces and created Edges in the same feature cannot tell its cells by name: the two pieces of a rim Face carry one name until the namer runs, and a new Edge has none. With the IDs it names the cells by its own record (`Band`).

## Contracts

**`OperationsWorld::split_band`**

- *Preconditions:* `faces` are Faces of one Body, each once; `edges` is not empty, each once; `width` is finite and > 0.
- *Postconditions:* the Faces are split; every point of a Face of `faces` of the band lies at a distance ≤ w + tol from the chain, measured across the Surface; every new Edge on the far side lies at w within its tolerance; the Faces outside the regions of the chains are unchanged.
- *Errors (`BandError`):*

| Variant | Data | When |
|---|---|---|
| `EdgeNotOnFaces` | the Edge | a chosen Edge bounds none of the Faces, or two |
| `TooWide` | the chain Edge, the Edge or chain Edge it meets (none for `NotRegular` and `SurfaceEnds`) | the band reaches the rest of the boundary otherwise than along whole Edges, another band, or a centre of curvature; the boundary beyond an end of the chain comes to a chosen Edge or to the other side of the chain before it reaches the distance; the curve at the distance lies outside the Faces |
| `LeavesSurface` | the Edge between two of the Faces on different Surfaces | the band would cross it |
| `EndNotFound` | the neighbouring Edge at a reflex corner | its Curve cannot be continued to the distance w (a Curve whose data end and that has no definition beyond them) |
| `OffsetFailed` | the chain Edge | the fit of the offset does not reach its accuracy (`OffsetError::NotConverged`), or the curve cannot be intersected with the Edges of the Faces |

The world is unchanged by an error.

**`LipFeature`**: `LengthNotPositive` (width or height), `NoEdges`, `NoRimFaces`, `NotSolid`, `Operation(Band(…))`, the errors of the move as for Hollow, `Reference`, `Check`.

## Costs

For a chain of n Edges, k ends and corners, a rim region whose boundary has L Edges, and a solid of F Faces:

| Step | Cost | Memory |
|---|---|---|
| chains | per chosen Edge a walk along its Loop with a joint per Vertex: O(n) | the chains |
| new Vertices | per end or corner the solution of the table at one Vertex: O(k) | |
| offsets | per chain Edge one curve: exact and O(1) for a Line or a Circle on a Plane, else a fit of 2 · `FIT_SAMPLES_PER_SPAN` geodesics per span | one Curve per Edge |
| checks | the boxes of the new curves against the boxes of the L Edges, an intersection per overlapping pair: O((n + L) log(n + L) + pairs) | |
| imprinting | `imprint_face` per Face, O(c · (c + Loops) · Lanes) for c chains in it | new Edges and Faces |
| the move | that of the local face operation ([local-face-operations.md](local-face-operations.md#costs)): an entry of the plan per Face of the solid, a search only at the Edges of the band, the check of the Faces that changed against all others, and a new Body of F Faces | a new solid of F Faces |

The new Body dominates on a large part (a housing of several hundred Faces) although only the Faces at the band move; whether the operation changes the Body in place instead is open point 1 of [local-face-operations.md](local-face-operations.md#open-points), for every local face operation at once.

## UI

A feature module `lip-feature.tsx` in `app/packages/ui/src/features`, in the registry, kind `lip`:

| Element | Content |
|---|---|
| definition | icon `lip` (new), label `token.Lip`, group `modify`, tabs `ON_FEATURES_TAB`, toolbar `lip` |
| new feature | `edges` from the selected Edges of solids, `rim` from the selected Faces of solids, `kind` `lip`, `width` `DEFAULT_LIP_WIDTH` = 1 mm and `height` `DEFAULT_LIP_HEIGHT` = 1 mm (the defaults of the earlier code base: a lip that shows on a housing of usual size), `propagate` true |
| page | Section `lip.section`; selection box `lip.edges` (kinds `edge`, a pick toggles one, hint `lip.edgesHint`); selection box `lip.rim` (kinds `face`, only Faces of solids as Hollow filters them with `pickedSolid`, hint `lip.rimHint`); choice field `lip.kind` (`lip.kind.lip`, `lip.kind.groove`); measure field `lip.width`; measure field `lip.height`, labelled `lip.depth` for a groove; checkbox `lip.propagate`; a measure field is marked invalid on `Parameter.LengthNotPositive` for its value |
| complete, previewable | at least one Edge and one rim Face |
| preview | the ghost preview of the result (`ghostPreview`), with the preview modes |
| command | `lip`, tip `tip.lip`, enabled in the model with a solid |

i18n keys, English and German: `token.Lip` ("Lip/Groove"), `tip.lip`, `lip.section`, `lip.edges`, `lip.edgesHint`, `lip.rim`, `lip.rimHint`, `lip.kind`, `lip.kind.lip` ("Lip (raised)"), `lip.kind.groove` ("Groove (sunk)"), `lip.width`, `lip.height`, `lip.depth`, `lip.propagate`; the errors `error.Operation.Band.EdgeNotOnFaces`, `error.Operation.Band.TooWide`, `error.Operation.Band.LeavesSurface`, `error.Operation.Band.EndNotFound`, `error.Operation.Band.OffsetFailed`, `error.Parameter.NoEdges`, `error.Parameter.NoRimFaces`; the text of `error.Parameter.NotSolid`, which speaks of combining ("only solids can be combined"), made general. The texts of the earlier code base (`cmd.lip`, `pm.lipPath`, `pm.lipFaces`, `pm.lipHint`, `err.lipFace`, `err.lipTooWide`, …) are a starting point, rewritten in the vocabulary of this UI.

## Translation of old files

The translator (`kernel/crates/fwpart/src/lib.rs`, a branch `"lip" => self.lip(f)` beside `shell`):

| Old field | New | Default, difference |
|---|---|---|
| `id` | the name drawn with `new_feature_name(Token::Lip)`; `features[id]` records it | |
| `kind` | `LipKind::Groove` for `groove`, else `LipKind::Lip` | absent: lip |
| `faces` (names) | `rim`, each name by `Builder::faces` | empty: the rule of the earlier code base, applied by the translator on the state of the kernel: per translated Edge, the one of its two Faces that lies on a Plane where exactly one does; an Edge without such a Face adds none, and the feature fails where the old one failed with `lipFace`: with `NoRimFaces` where no Edge adds one, with `EdgeNotOnFaces` for an Edge none of whose Faces is in the rim |
| `edges` (`{faces, at}`) | `edges`, each by `Builder::edge` | empty: `NoEdges` where the old failed with `missingReference` |
| `width` | `width`, driven by its expression where the old file gives one (`"=w"`) | absent: 0, `LengthNotPositive` where the old failed with `invalidValue` |
| `height` | `height` | the same |
| `propagate` | `propagate` | absent: true |

What the translator needs from the located block: the interior points of the Faces named in `faces` and in the Edge references (`face_points`), the middle of every Edge (`at`); for `faces: []` the Surfaces of the two Faces of each Edge in the state of the kernel. The old part holds one solid with all its lumps, and its lip worked on all of them; the new feature works per solid, which gives the same. `surfaces` is not touched.

The earlier code base propagated by the tangent chain of an Edge among all Edges of its Vertices; the new feature propagates along the boundary of the rim. The two differ only where a chain would leave the rim or branch, where the old lip failed (`lipTooWide`, `lipNoEdges`).

**Old errors and new codes:**

| Old | New |
|---|---|
| `nothingToCut` (no solid) | `Parameter.NotSolid`, or a reference error where nothing resolves |
| `invalidValue` (width or height ≤ 0) | `Parameter.LengthNotPositive` |
| `missingReference` | `Parameter.NoEdges`, `Parameter.NoRimFaces`; an unresolved reference fails in the translator (`Query`) |
| `lipFace` (a rim not planar; no single planar Face beside an Edge) | `Parameter.NoRimFaces` where no Edge has one, `Operation.Band.EdgeNotOnFaces` for an Edge without one among others; a curved rim is no error any more |
| `lipTooWide` | `Operation.Band.TooWide` |
| `lipNoEdges` | `Operation.Band.EdgeNotOnFaces` |

**Where the result differs from the old one:**

| Case | Old | New |
|---|---|---|
| a closed chain on a planar rim between walls along the normal (the tray, the housings) | the extruded band united or subtracted | the same volume |
| the side of a lip or a groove beside a leaning wall | stands along the normal of the rim | the same: a step along the normal where it bounds the result (as built, 12) |
| a groove at an open chain end at a reflex corner | reaches 0.5 · min(w, h) past the neighbouring wall (`GROOVE_PAST`) | ends flush with it (open point 2) |
| a groove beside a round between rim and wall | cuts into the round within 0.5 · min(w, h) of the chain | the round is taken out and built again between the wall and the floor of the groove |
| a curved rim | refused (`lipFace`) | built |
| a lip that runs into another part of the solid | united through | `Crosses` until the skin unites it |
| no rim Faces given | the planar Face beside each Edge | the translator chooses them by the same rule; a new feature requires them |

## Tests

### Unit tests (`pm-operations`, modules `band`, `extend` and `skin`)

Built: the module `band_tests` (every row of the two tables of the band and its failures; the band moved as the feature moves it, against the extrusion of the band and a Boolean, at each Vertex of the table of the skin, for a lip and a groove: a closed band, an end on the boundary of the rim, an end inside it at a Vertex of four Faces; a round between rim and wall built again on the moved band; a band across a Cylinder; a step that runs into an overhang, `Crosses` with the Edge of the step), `extend_tests` (an arc at a reflex corner), the mapped copy of the Edges in `pm-topology`, the feature (`lip_tests`), the round trip through the file in `pm-api`, the translator and the module of the UI. The exact offsets are tested against the ends of the geodesics where `Offsets` lives (`pm-geometric-algorithms`); the existing tests of Extend Surface, Hollow, Offset Surface, Thicken, Move Face and Draft run unchanged with the IDs in the cells.

- Each row of [the boundary of the band](#the-boundary-of-the-band) on a planar rim: a smooth chosen continuation, a mitre at a convex and at a reflex corner of the rim, an unchosen Edge at a convex and at a reflex corner, a square end, a closed chain and a ring Edge; the new Vertex against its construction by hand.
- Each row of [the band against the rest of the rim](#the-band-against-the-rest-of-the-rim): apart; on whole Edges (w equal to the width of the rim); crossing; touching in a point; on part of an Edge; the bands of two chains passing each other, crossing, a ring offset through a mitre of another chain, coinciding offsets (`TooWide`); w beyond the radius of a round of the rim towards the band; an Edge between two pieces of one Plane crossed; an Edge to a Face on a Cylinder reached (`LeavesSurface`); a hole inside the band.
- The exact offsets (a Line on a Plane moved, a concentric Circle) against the fit of the general case: the same points within the linear resolution.
- `extend_edges` after the lift: its existing tests unchanged.
- The skin: each row of the table of Vertices, for a lip and for a groove; the Vertex of four Faces against the same solid built by an extrusion of the band and a Boolean; a step Face made to cut a Face apart (`Crosses` with the Edge of the step); the existing tests of Hollow, Offset Surface and Thicken unchanged with IDs in the cells.

### Part tests (`pm-testing`), from the old test of the earlier code base, with its values

A tray of 60 × 40 × 20, hollowed with walls of 2 inside and its top opened: the rim is a ring of 60 × 40 outside and 56 × 36 inside at z = 20.

| Part | Expected |
|---|---|
| lip w 1, h 1.5 on the four inner Edges | volume + (58 · 38 − 56 · 36) · 1.5 = + 282; top at z = 21.5 |
| groove, the same | volume − 282; floor at z = 18.5 |
| lip on one inner long Edge (its neighbours meet it at reflex corners) | + 56 · 1 · 1.5 = + 84; the ends flush with the short inner walls |
| groove on one inner long Edge | − 84 (the rule of the earlier code base gives − 85.5, see the table of differences) |
| the tray with its four upright Edges rounded with radius 6 before the hollow (inner rounds 4), lip on one straight inner Edge, propagating | + (A(58, 38, 5) − A(56, 36, 4)) · 1.5, A(a, b, r) = a · b − (4 − π) · r² |
| the same without propagation | + 48 · 1 · 1.5 = + 72 (the straight Edge of 56 − 2 · 4, square ends) |
| the tray mirrored at its base plane, lip and groove on its four inner Edges | the same volumes; the lip down to z = −21.5, the floor of the groove at z = −18.5 |
| lip w 2 on the four inner Edges | the band is the whole rim: + (60 · 40 − 56 · 36) · 1.5 = + 576, the outer walls grow, no step outside |
| lip w 2.5 | `TooWide` |
| width 0 | `LengthNotPositive` |
| no Edge, no rim Face | `NoEdges`, `NoRimFaces` |
| two trays as two Bodies, a lip on the inner Edges of both | each Body with its lip, + 282 each |
| an extruded quarter of a disc of radius R = 20, length L = 30, lip w 2, h 1 along the Edge where its Cylinder Face meets a radial side Face | + L · (w / R) · ((R + h)² − R²) / 2 = + 61.5 (the band an angle w / R across the Cylinder, its side along the radius) |
| the tray with a draft on its walls before the hollow, lip on the four inner Edges | the inner side of the lip stands along the normal on the inner Edges: + 1.5 · (2a + 2b + 4) with a × b the inner rectangle at the rim |
| every part above moved by a rigid motion | the same volumes |

Built in `kernel/parts/lip/`, 18 parts, each value checked by hand in its `.test.toml`: the four inner Edges (11712 + 282 = 11994, groove 11430), one inner long Edge (11796, groove 11628, the end wall of the groove merged with the short inner wall), w 2 (12288), w 2.5 (`TooWide`), width 0 (`LengthNotPositive`), no Edge (`NoEdges`), no single planar Face (`NoRimFaces`), the rounded tray with and without propagation, the mirrored tray with a lip and with a groove, the drafted tray (11533.9004 + 269.3892 = 11803.2896, the inner side of the lip a step of its own beside each drafted inner wall), two trays as two Bodies (11994 each), the quarter disc (9424.778 + 61.5 = 9486.278), and the rigid motion for the lip on the four inner Edges and the groove on one inner long Edge. The other parts under a rigid motion are not built.

### Translated old parts

`js-handle-right`, `js-handle-left`, `js-handle-cover`, `hair-dryer-shell-right`, `hair-dryer-shell-left`, the fixture `shell-lofted-handle-widened-133134` and the two bug reports with `faces: []` (`2026-10-19-191226-fillet-on-rim`, `2026-10-19-191040-fillet-on-chamfer-on-cutout-of-shell-of`): translated, regenerated, the check passes, and the volume against the one the old code base reports, equal where the table of differences names no difference for the part.

## Open points

None. Decided at the sign-off:

1. **The side of a lip beside a leaning wall continues the wall** (the rule: no kink, no special case); the earlier code base stood the side along the normal of the rim. The two halves of a housing mate either way: they mate along the outer side of the lip and the outer wall of the groove, which are steps along the normal at the distance w. *Replaced on 2026-12-15 by as built 12: the side stands along the normal.*
2. **A groove ends flush with the neighbouring wall at a reflex corner** (the rule); the earlier code base ran 0.5 · min(w, h) past it, a margin without a principle. The two old handles and the hair dryer shell, whose grooves run on closed chains, are not affected.
3. **A band across Faces of different Surfaces is refused with `LeavesSurface`** until a part needs it: `Offsets` measures on one Surface, and a band across a smooth Edge to a Face on another Surface needs geodesics that cross Edges. The old parts have planar rims.
4. **Gaps, drafts and the mating pair** are not in this feature. The old parts give the groove a width 0.1 above that of the lip by hand; a draft of the sides and a gap would be parameters of the same rule later.

**Closed on 2026-12-15:** the Lip of the translated hair dryer shells, whose walls are a round of the junction and a loft beside it, failed in the skin where both grew beyond the end of the loft. On steps the walls beside a lip no longer grow (as built 12), and the left shell builds; the extension itself stays open in [hollow.md](hollow.md), "a blend on a loft in the skin" under the extension of the loft.

**Decided and built on 2026-12-15: the bands of two chains that overlap** (open since 2026-12-14). The groove of the right hair dryer shell (feature 44, "Parting groove", w = h = 1.1) runs on both Edges of a strip of the rim 2 mm wide (the junction of barrel and handle, 173 mm long): the earlier code base resolved one of its picks, at (39.35, −42.61, 0), to the Edge across the strip (located at (40.91, −43.86, 0)), and the propagation carried each side to a chain of its own. The two offsets pass each other by 0.2 mm without meeting: each lies inside the band of the other chain. The band refuses it (`TooWide(963, 882)`, from the check that every new Edge bounds the band of its chain); the earlier code base united the extruded bands of all chains and cut the union. Measured with the earlier kernel on the file cut off after the groove: the groove takes 912.4 mm³ (57,280.47 before, 56,368.03 after; this kernel agrees to 0.4 mm³ before it); without the pick across the strip 741.5 mm³, so that pick adds 171 mm³, the band of 1.1 × 1.1 along the strip less the overlap of 0.2 mm.

A rule that would replace the row "the offsets of two chains meet: `TooWide`" (and the check behind it): *the band is the part of the rim within w of any chain, the union of the bands of the chains.* The band of one chain stays as it is defined (bounded by its chain, its offset and its end curves); a piece of the rim is in the band when the band of at least one chain holds it. Its rows:

| Two bands | Today | By the rule |
|---|---|---|
| apart | built | the same |
| the offsets cross | `TooWide` | each offset is cut at the crossing (a new Vertex); its pieces inside the band of the other chain bound nothing |
| one offset inside the band of the other, or both (they pass each other, the case of the groove) | `TooWide` | the offsets inside the other band bound nothing: the strip between them is band |
| the offsets coincide (the widths add up to the width of the rim between the chains) | `TooWide` | the coinciding offset bounds nothing: the two bands meet along it |
| a band reaches a chain Edge of the other chain | `TooWide` | the same as inside: that chain Edge bounds the band on its side only |

Cost of the rebuild: in `pm-operations::band`, the pairwise check of new curves becomes cuts of both curves where they meet (as an Edge between two rim Faces cuts them today); the flood of a chain's band stops at its own offset only, the pieces reached from several chains are one band, and new Edges with the band on both sides are not imprinted (or merged away after the imprint); the unit tests of the five rows and a part test of the strip. The move and the skin are unchanged: they get one band. About a day.

The rule was signed off on 2026-12-15 on the user's instruction to sign off design decisions alone, and built as written for the first three rows and for an end of a new curve of one chain inside the faces that lies on a new curve of another chain (that curve is cut there). The new Edges with the band on both sides are imprinted and then merged away (`merge_faces_along`), with the Edges their Vertices split. Two rows are not built and stay `TooWide`: coinciding offsets (two curves that overlap), and a band that reaches a chain Edge of the other chain (its offset would leave the rim). With it the groove of the right hair dryer shell splits its band; its move then needed two more changes (as built, 13 and 14).

## As built

Corrections of the signed-off design, made while building it; the text above is corrected:

1. **The move is `local_operation`, not `offset_solid`.** The principle is Move Face of the band, and Move Face is the local face operation, which takes the blends beside the chosen Faces out and builds them again. With `offset_solid` a round between rim and wall would have become a step (`Inner`); with the local face operation it follows the band, as it does for Move Face. The row of the table of the move is corrected, and the difference to the earlier code base at a groove beside a round.
2. **Regions are Faces on equal Surfaces**, not the test of `merge_faces_along`: the distance is measured in the one parameter plane of the region.
3. **`Band` carries `chain`**, and `sources` lists also an Edge of the Faces that an offset lies on (`BandEdge::Offset`).
4. **A point of the band on an Edge between two rim Faces of one region splits it**, also an end point, not only a crossing of the offset.
5. **The neighbour goes on by the definition of its Curve** (`continued_pcurve`), not by `FaceAlgorithmsEdgeRef::continuation`: an intersection Curve whose data end at the Vertex gives `EndNotFound`.
6. **The point on a closed neighbour** is taken on the Edge or beyond its Vertex, whichever holds it, in the table both Extend Surface and the band use; before, it was always taken beyond the Vertex, which failed for a band ending on an arc at a convex corner and for Extend Surface at an arc at a reflex corner.
7. **A step at any other Edge of the band is `Side(Edge)`**, as Move Face names it; the design named only the steps at chain, offset and end Edges.
8. **Width and height are drivable** (`FeatureParameter::Width`, `FeatureParameter::Height`); the design said the translator refuses expressions.
9. **The translator's rule for `faces: []`** fails with `NoRimFaces` where no Edge has a single planar Face, not with `EdgeNotOnFaces`.
10. **The feature has no `parameter_locations`**: no number of it is dragged in the view.
11. **A groove ending at a reflex corner beside a wall along the normal** has its end step in the plane of that wall, facing as it does. The design kept them as two Faces; a solid has no two Faces side by side on one Surface that it does not keep apart on purpose, so the result of every local face operation merges the Faces it brings side by side on one Surface as a Boolean does, and leaves those the solid already kept apart (a Split Line) ([local-face-operations.md](local-face-operations.md#regularization)). The end wall of the groove is the short inner wall continued down to the floor, named `Merged` of the wall and `End(neighbouring Edge)`.
12. **The band moves on steps** ([an image on steps](local-face-operations.md#an-image-on-steps)), which replaces open point 1. The signed-off rule let a wall beside the chain grow up to the top of a lip, on its own Surface; on the hair dryer shells that wall is a loft and a round of the junction, which the skin cannot grow beyond the end of the loft (`Skin.VertexSplits`), and the earlier code base, which the shells must match, stood the side along the normal. A lip is now the solid united with the band extruded along its normal and a groove the solid less it: a step along the normal stands on an Edge of the band where it bounds the result, and the wall meets the image of the band as before where the step would lie on the wall itself or in the material that stays. Walls along the normal (every tray, the housings) give the volumes they gave; the inner walls beside a lip are one Face with its inner side, a step in their plane, named `Merged` of both; the drafted tray gives a vertical inner side of the lip (11803.2896 instead of 11813.6299); the left hair dryer shell builds to its end, 57,733.065 mm³ against 57,733.500 of the earlier kernel. Decided and signed off on 2026-12-15 on the user's instruction to sign off design decisions alone. The special case of the ruled side, a Plane or a Cylinder or Cone, now takes the direction of its ruling from its two images instead of the normal of the Face it is planned from, so that a step on steps, whose images are the Edge and its image, finds its Plane whichever of its two Faces it is planned from.

13. **A step closes at a Vertex along its section with the Face beside it.** The groove of the right hair dryer shell ends its band at the channel of the cable, a Cylinder across the step: the corner of the step on it is an arc of the Cylinder, not the line between its two points, which the skin had taken as the only corner of a step ([local-face-operations.md](local-face-operations.md#an-image-on-steps)).
14. **A blend is built again between the Faces that descend from its supports by their names.** A step in the plane of a wall merged with it is named `Merged` of both; the round between the wall and the band was then lost (its supports kept no Face of the name of the wall), which the tolerance of the volume of a part test did not show. A Face holds the name of each of its parts (`Name::holds`) and descends from the Face whose name it holds, unless it holds a name that held it before, of a Face merged from a piece of it ([local-face-operations.md](local-face-operations.md), "The Edge of a blend in the result"); the round is built again on the merged wall.

The right hair dryer shell builds to its end: 56,459.206 mm³ against 56,459.65 mm³ of the earlier kernel.

Not built or not verified:

- The bands of two chains whose offsets coincide, or of which one reaches a chain Edge of the other (`TooWide`).
- The continuation of a neighbouring Edge along the intersection of the Surfaces of its Faces or along a round (`EndNotFound` instead).
- A band across Faces of different Surfaces (open point 3, `LeavesSurface`).
- The translated old parts other than the two hair dryer shells (`js-handle-*`, the fixture, the two bug reports): the translation is tested on small old parts written in the tests; the shells are translated from their located files and build to the volumes of the earlier kernel ([fwpart-compatibility.md](fwpart-compatibility.md)).

## Links to add

Added.

- README.md, the list of features: an entry "Lip/Groove" with the rule in one sentence and a link to this document.
- [hollow.md](hollow.md), Steps: the reading of the rule at a Vertex of four Faces, and a link to this document as its first user; the change of `SkinCell`.
- [surface-features.md](surface-features.md), section Extend Surface: a link to this document, which uses its table for the ends of the band (the function lifted out of `extend_edges`).
- [edge-sweeps.md](edge-sweeps.md) and [local-face-operations.md](local-face-operations.md) link here already.
