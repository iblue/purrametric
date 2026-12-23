# Extrude: start offset, draft, direction and offset at the end

This document specifies how an extrude starts in a plane parallel to the sketch (start offset), how its sides taper or widen (draft), in which direction it goes (direction) and how an end can lie at an object in front of or behind it (offset at the end). It names goal, principle, the tables of cases, the errors, the names and the translation from the programs of the library. How the code is documented is in [writing-docs.md](writing-docs.md); the overall goal of the library is in [library-goal.md](library-goal.md).

## Goal

An extrude can

1. **start at a start plane** that lies parallel to the sketch at a distance s. In CADFS this is an extrude with a second direction on the same side as the first: the body lies between the two depths. Shown by the references: 00231205 extrudes `foot_servo_width + 1.5` and as the second direction `1.5` on the same side, the body is `foot_servo_width` thick; 00435445 builds a plate between 700 and 725 mm, under which further features build the legs from 0 to 700.
2. **build each side with a draft**: angle α and direction (outward or inward), per side. In CADFS `hasDraft`, `draftAngle`, `draftPullDirection` and for the second direction `hasSecondDirectionDraft`, `secondDirectionDraftAngle`, `secondDirectionDraftPullDirection`.

3. **go in a direction oblique to the sketch** given by an edge, a line of a sketch, a planar face, a construction plane or a base axis. In CADFS this is an extrude of several groups in planes oblique to that of the first entity: it extrudes all in the direction of the first ([library-volumes.md](library-volumes.md), Principle). A parameter for the direction of a single sketch does not occur in the programs; it is the same parameter.
4. **end at an object with an offset**: an end up to a vertex, a face, the next body or a body that lies at a distance in front of the object (toward the start) or behind it. In CADFS `hasOffset`, `offsetDistance`, `offsetOppositeDirection` and for the second direction `hasSecondDirectionOffset`, `secondDirectionOffsetDistance`, `secondDirectionOffsetOppositeDirection`.

Everything is a parameter of the one extrude feature with protocol, file and UI, not an emulation in the translator.

## Principle

### 1. The start plane replaces the plane of the sketch

Before anything else, the profile is moved by s · n into the start plane, n the direction of the extrude (the normal of the sketch, reversed with `flip`). From there the extrude is built as if the sketch lay in the start plane: every length, every end, the cap at the start and the places of the parameters refer to the start plane. s may be negative (the start plane lies behind the sketch). Without an offset (`ExtrudeStart::Sketch`) the start plane is the plane of the sketch; that is the special case s = 0 and delivers the same.

Because s is measured along n, the start plane changes sides with `flip`: the whole extrude is reversed. A mirrored feature therefore needs nothing more than the reversed `flip` it already has.

| End | with start plane |
|---|---|
| Blind L | from s to s + L along n |
| Two Sides | the first from the start plane along n, the second from it against n |
| Symmetric L | L/2 on each side of the start plane |
| Up To Vertex | the distance of the point from the start plane; it must lie in front of it (`EndOnWrongSide`, `EndInSketchPlane` refer to the start plane) |
| Up To Face | the plane or surface must lie in front of the start plane, measured from every point of the moved profile |
| Up To Next, Up To Body | the faces the profile meets beyond the start plane; a start plane in the material starts in the material like a sketch on a face |
| Through All | the bodies must end in front of the start plane; the length is the diagonal of the box of the bodies and of the moved profile |
| Surface | the sheets from the moved contours, as without an offset |

Each side of an Extrude preview shows its direction from the moved profile. A blind side has a length to drag. Up To Vertex, Up To Face, Up To Body, Up To Next and Through All instead carry a direction alone, even when the end cannot be reached. The arrow has a fixed screen length and takes no pointer input. Viewed along its axis, a dot in a circle points towards the viewer and a cross in a circle points away.

The offset has no errors of its own; the existing ones apply relative to the start plane. An offset that is not finite is a violated precondition.

### 2. Draft: the boundary moves in its plane, corners stay corners

A side with draft (α, direction) is the body the profile sweeps while it moves from the start plane along the side and its boundary at every height h (the distance from the start plane) moves by h · tan α perpendicular to itself in the plane: away from the region (outward) or into it (inward). Each edge of the profile moves this way by itself; neighboring edges are extended or shortened to where they meet again: a corner stays a corner (no rounding), a tangent transition stays tangent. The cross section at height 0 is the profile itself, the start plane is the neutral plane. The wall of a thin extrude is a profile like a region, and a draft acts on it as here: outward it thickens with the height, inward it thins ([thin-features.md](thin-features.md), section 5).

From this the surfaces and edges follow, without a further rule:

| Cell of the profile | Cell of the side | Geometry |
|---|---|---|
| Line | side face | plane through the line, inclined by α against the direction n |
| Arc, Circle | side face | cone about the axis of the circle with the half opening angle α; radius r ± h · tan α (+ where the region lies inside the circle and the draft goes outward, or outside and inward) |
| Ellipse, Spline | side face | the sweep of the drafted ruling along the curve: the line through each point of the curve inclined by α against n in the plane across the curve there, leaning out of the region or into it as the draft goes, which the curve carries along without turning about its tangent. The surface the feature Draft gives a face extruded from the curve ([draft.md](draft.md)): exact, developable, regular as long as h · tan α stays short of the radius of curvature on the side the boundary moves to |
| vertex, tangent transition | side edge | the common generator of both surfaces: a straight line; also beside an ellipse or a spline, whose ruling at the vertex is that of its neighbour (the same foot, the same normal of the boundary), the surfaces tangent along it |
| vertex between two lines | side edge | intersection of two planes: a straight line |
| vertex between line and arc, two arcs | side edge | a conic: plane ∩ cone lies in the plane; two cones with parallel axes and the same angle intersect in a plane, because the quadratic terms of the two equations are equal. Exact as a rational quadratic curve; where it runs through the apex of a cone, a straight line |
| vertex beside an ellipse or a spline, not tangential | side edge | the curve in which the swept ruling meets the surface of the neighbour, which has no closed form: not built, `Unsupported` with the ellipse or the spline |
| face of the profile | start cap | the profile in the start plane |
| face of the profile | end cap | the moved profile at the end: lines and circles in the plane at the end, an ellipse or a spline as the parameter line of its swept ruling at the height of the end (its offset by H · tan α, exact on the side face and fitted in the plane of the cap), cut at the ends of the side edges |

The corner at the end is the point at which the side edge meets the plane at the end. It is unique, because the side edge stays on the same branch on which it starts at the vertex: for line–arc the corner at every height is a root of a quadratic equation, for arc–arc one of the two intersection points of two circles; the branch is fixed by the sign at the vertex and stays so as long as the discriminant is positive over [0, H]. The discriminant is quadratic in h, its minimum over the interval has a closed form.

**Checked at the end** and at every height where edges vanish (below). Between two of these every quantity runs such that a valid upper end means a valid body: the length of a line between two corners and the radius of a circle are linear in h, so positive between two positive values; a corner exists throughout if the discriminant is positive over the whole interval; a boundary that overlaps at one place continues to overlap, because all edges move at the same speed in the same direction relative to the region. An ellipse or a spline is checked over the whole height instead: its swept ruling is proven regular over the side face (the proof every sweep surface has), else its moved copy reaches a centre of its curvature on the way and folds.

**A loop that closes.** A loop ends where the moved loop no longer encloses an area; its side faces meet in what remains of it. Shown by the references: a square of 10 inward at 12° over 25 becomes a double pyramid (00166866: 8 planar faces, apexes at ±5/tan 12°), a hole that closes up with a draft outward ends as a cone apex in the material (00324043).

| What remains | Loop | Result |
|---|---|---|
| a point | a circle alone that shrinks to its center | cone up to the apex (pole of the surface), without an edge at the end |
| a point | lines whose corners all meet where the first edge vanishes (square, equilateral triangle, every tangential polygon) | pyramid: every side face a triangle, the side edges run together in one vertex |
| a point | arcs at the corners of such lines (a rounded square) | the arcs vanish first (below), then the pyramid of the lines that stay |
| a ridge | lines of which two opposite ones coincide (rectangle, also a rounded one) | not built: `DraftCollapses` |

**An edge that vanishes while the loop remains.** The boundary travels up as a front. Where one of its edges shrinks to nothing, its side face ends in a point, and from there on its two neighbours meet in a corner of their own, by the same rule as at a vertex of the profile. A plate with round corners therefore gets sharp ones above the height at which the radius is used up: each cone ends in its apex, and the side edge between the two planes starts there. The way of a loop is cut at the heights where edges vanish, in their order from the start up:

| Edge | Beside it | Vanishes | Then |
|---|---|---|---|
| line | two corners that move straight | where its length, linear in h, reaches 0 | its neighbours meet in a new corner |
| arc | tangential at both ends | where its radius, linear in h, reaches 0, as a whole in its center | its neighbours meet in a new corner |
| several edges side by side | | at the same height in one point | the edges beside them meet in a new corner; where they lie on one line (a tooth worn off a straight wall), the side edge there is smooth |
| several edges side by side | | at the same height in different points | not built: `DraftCollapses` |
| arc | a sharp corner | where the corner has used it up, at a height without a closed form | not built: `DraftCollapses` |
| line | a corner that bends (a conic) | at a height without a closed form | not built: `DraftCollapses` |
| arc | tangential, its neighbours running against each other (a slot) | where the two lines reach each other | not built: `DraftCollapses` (a ridge) |

At every such height the front is checked against itself like the profile at the end: a front that is cut in two there loses one of its parts later on, and the end alone would not show it. A height where edges vanish keeps the minimum size from the start, from the end and from the next such height.

A hole that closes is missing in the cap at the end. An outer loop that closes ends the body: there is no cap at the end. An outer loop closes only where the area shrinks (draft inward); every hole then grows into it before it closes (`DraftCrosses`). Which loop lies outside therefore follows from the direction: with a draft inward only an outer loop closes, outward only a hole.

### 3. Draft per side

| Extent | Draft |
|---|---|
| One Side | the draft of the side (`draft`) |
| Two Sides | `draft` for the first side, `secondDraft` for the second, each by itself |
| Symmetric | `draft` for both halves: each tapers or widens away from the start plane |

A side without draft is the prism as before. The special case of a prism through both sides applies only where neither side has a draft; a side with draft is always a tool by itself, the tools of both sides are united (as with ends at surfaces and bodies). This agrees with the references: 00568407 (Symmetric, 45°) has ten planar faces, the four sides are split at the plane of the sketch.

If a side with draft does not end at a length (Up To Face, Up To Next, Up To Body, Through All), its tool reaches as far as the straight tool (up to the reach of the side) and is cut there like it; the draft applies up to the reach. A draft inward that closes the profile before the reach then fails, even if the end were nearer (see Open points).

A surface (sheets from contours) has no draft: an open contour has no outside and no inside (`DraftOnSurface`).

### 4. Errors

| Case | Error |
|---|---|
| α not in (0°, 90°) | `ParameterError::DraftAngleOutOfRange` |
| draft of a surface | `ParameterError::DraftOnSurface` |
| an edge that is neither a line, a circle, an ellipse nor a spline (a curve on a surface), or whose swept ruling is not built (a spline that leaves the plane of the profile) | `SweepError::Unsupported(edge)`, the same code as for an edge that cannot be revolved: there is no surface for it |
| a vertex beside an ellipse or a spline that is not tangential | `SweepError::Unsupported(edge)` with the ellipse or the spline: its side edge has no construction yet |
| an ellipse or a spline whose swept ruling is not proven regular up to the end: its moved copy reaches a centre of its curvature, where it would reverse | `SweepError::DraftCollapses(edge)` |
| an edge shrinks to nothing by the end or reverses in a way the table of the edges that vanish (section 2) does not build, or two neighboring moved edges no longer meet | `SweepError::DraftCollapses(edge)` |
| an outer loop closes while a hole grows into it | `SweepError::DraftCrosses(edge, edge)` |
| the moved profile at the end crosses itself or another loop | `SweepError::DraftCrosses(edge, edge)` |

### 5. Names

The names depend neither on the draft nor on the offset: side faces `Side(entity)`, the cap at the start plane `Start(regions)`, the one at the end `End(regions)`, as with the straight extrude. Whoever switches draft or offset on or off keeps the references to the faces. The cells are the same (`SweepCell`): the side face of an edge, the copy of the edge at the start and its moved copy at the end, the side edge of a vertex.

### 6. Translation from the programs

CADFS measures both depths from the sketch. The second direction lies on the side of the first where `secondDirectionOppositeDirection` (true if the program says nothing) equals the direction of the first, each with the sign of a blind depth (see `Builder::extrude`).

| first | second (on the same side) | kernel |
|---|---|---|
| Blind d₁ | Blind d₂, 0 < d₂ < d₁ | start offset d₂, One Side Blind d₁ − d₂ |
| Blind d₁ | Blind d₂ ≥ d₁ | not translated (the second depth reaches beyond the first) |
| any | Blind 0 | One Side without offset |
| Through All, Up To … | Blind d₂ > 0 | start offset d₂, One Side with the end of the first |
| any | Up To … | not translated (From: Surface is not built) |

Draft: `hasDraft` with `draftAngle` (default 3°) and `draftPullDirection` (false: outward, true: inward; shown by 00052995, a circle with 5° that grows with the default, and 00137536, a circle with 10° and `true` that shrinks) is the draft of the first side or, for Symmetric, of both halves; `hasSecondDirectionDraft` with the fields of the second direction is the draft of the second side. An angle of 0 is no draft; a negative angle is the draft of the other direction.

### 7. Direction: every length along d, the caps parallel to the sketch

The extrude has a direction d, a unit vector. Without a choice, d is the normal z of the sketch. With a choice (`direction`, an `AxisChoice` like the direction of a linear pattern) d is the direction the object gives (`AxisChoice::chosen`: a straight edge or line its direction, a circle, arc or a face on a surface of revolution its axis, a planar face or construction plane its normal, a base axis its direction), turned to the side of the normal of the sketch (d · z > 0). `flip` reverses d, as it reverses the normal without a choice. The n of sections 1 to 6 is this d: each side goes along d (the first) or against d (the second).

From this everything follows, without a further rule:

- **Every length is measured along d**: the depth is the length of the side edges, not the height above the sketch. A profile of area A, extruded by L, has the volume A · L · (d · z). Shown by 00098000: 20 bodies from regions of equal area and equal depth have the volumes 88 to 266 instead of 343 in the reference, the factor of the cosine.
- **The caps stay parallel to the sketch**: the cap at the start is the profile in the start plane, the one at the end the profile moved by L · d. The plane at the end of a side of length L lies at the height L · (d · z) above the start plane.
- **The start offset** s moves the profile by s · d.
- **An end up to a vertex or a plane parallel to the sketch** ends in the plane through the point parallel to the sketch: L = h / (d · z), h the height of the point above the start plane, measured along the normal on the side. Whether the point lies in front of the start plane (`EndOnWrongSide`, `EndInSketchPlane`) is decided by h.
- **An end at an inclined plane, a curved surface, at bodies** intersects the lines from the profile along d with the object, as before; the reach of the tool is the length along d with which every point of the profile gets beyond the object.
- **Through All and the end at bodies** measure the position of the bodies against the start plane as height along the normal on the side: if they lie behind it, the side finds nothing (`BodiesBehindSketch`, `EndNotReached`). The length through all is the diagonal of the box plus margin, along d: every point of the profile thus leaves the box.
- **Surface**: the sheets from the contours along d.

| Choice | d |
|---|---|
| none | z, with `flip` −z: the special case, it delivers the same as a choice along z |
| object whose direction does not lie in the plane of the sketch | the direction of the object on the side of z, reversed with `flip` |
| object whose direction lies in the plane of the sketch (\|d · z\| · size of the profile ≤ linear resolution), a solid, or an end that measures a height over the start plane (up to an object, through all), or a start offset | not built: `DirectionInSketchPlane`: a face sweeps no volume in its plane, and no height is reached along the direction |
| the same, a surface (curves) with blind or symmetric lengths from the sketch | the sheet in the plane of the sketch: the profile moved by the length along d, one planar face per edge, front the contour × d; `Folds` where the contour crosses d to both sides, `TooShort` where an edge runs along d ([sweep.md](sweep.md), section 3a; *signed off by the user on 2026-12-08*) |
| object that gives no direction (sphere, ellipse, free form) | not built: `NoDirection`, as for the linear pattern |

The objects are those of the direction of a linear pattern (`AxisChoice`), plus a sketch, which, like a construction plane, gives the normal of its plane.

A **draft** is defined via the normal (the side faces are inclined by α against it, the neutral plane is the start plane); the operation builds it only perpendicular to the sketch. A side with draft and a direction oblique to the sketch fails with `DraftOblique`; a direction parallel to z is the special case and builds the draft.

**Mirroring:** a mirrored feature reverses `flip`, because the mirrored sketch has the reversed normal. Because d is turned to the side of the normal before `flip` acts, the side stays right. The object of the direction follows the rules of the seed ([`seed`](../kernel/crates/features/src/seed.rs) rules 1 and 3): a line of the sketch moves with it, an object of the model is resolved anew for the copy, like an axis from an edge of the model.

**Names** do not depend on the direction.

**References** in the order of the feature: the profile, the objects of the ends, the object of the direction, the scope.

**Translation:** the translator gives a group whose plane lies oblique to that of the first entity the direction of the normal of the first group: its sketch as the choice (`AxisChoice::On` with the sketch; a sketch gives the normal of its plane, like a construction plane), and `flip` such that it goes in the one direction of the program, as for a group in an antiparallel plane. Parallel and antiparallel groups need no choice: their normal is the direction. The sketch and not the face it lies on gives the direction, because the translator builds an extrude of the program as one feature per group: the first group may already have changed the face when the oblique one follows (00908503: `Reference.Lost`, as long as the face gave the direction).

### 8. Offset at the end: the object is moved along the side

An end at an object (up to a vertex, a face or plane, the next body, a body) has an offset o in mm, with sign. The side ends at the object moved by −o · d_s, d_s the direction of the side (d for the first side, −d for the second): a positive offset moves the end toward the start, a negative one beyond the object. At the moved object the side ends by the same rule as without an offset; o = 0 is the object itself. Blind, Symmetric and Through All end at no object and have no offset: a length already is the position of the end.

| End | with offset o |
|---|---|
| Up To Vertex | the point moved by −o · d_s: L − o |
| Up To Face, plane parallel to the sketch | the plane moved: L − o |
| Up To Face, inclined plane | the plane moved by −o · d_s, not along its normal: every line from the profile ends o earlier |
| Up To Face, curved surface | the surface moved by −o · d_s (a translation, not an offset surface): every line ends o earlier |
| Up To Next, Up To Body | the bodies moved by −o · d_s: every line ends at the first face of the moved bodies beyond the start; a sketch on a face starts in the moved material if the offset pushes it beyond the start |

The errors are those of the end without an offset, referred to the moved object: an offset that moves the end behind the start fails like an object behind the sketch (`EndOnWrongSide`, `EndPlaneNotAhead`, `EndNotReached`). An offset that is not finite is a violated precondition.

**Translation, not offset surface.** CADFS moves the object along the direction: its `opExtrude` calls the parameter `endTranslationalOffset`, and the end of an extrude up to the end cap of a block of height 100 with o = 10 lies at 90 (00629112). The parts of the library do not decide it: all that become correct end at planes parallel to the sketch, where translation and offset surface are the same; the only one with an inclined plane (00603367, o = −5.5) fails earlier at another feature. An offset surface along the normal of the face would be a different kind of end with geometry of its own and not a special case of this.

**Data layout.** The offset is part of the end at an object: `EndCondition::UpTo { object, offset }` with `EndObject` (Vertex, Face, Next, Body). So an end without an object has no offset, already in the type, and the one rule lives in one place (`side_end`): move the object, then end as without an offset. The protocol and the file keep the flat kinds of the end as the UI offers them (`upToFace`, `upToNext`, …), each with the field `offset`; the file writes it only where it is not 0, so old files stay the same.

**The cut at the bodies is shared.** The pieces of a tool outside all solids (`outside_solids` of the tool module) serve the end up to the next body and the Rib, which grows a slab in the plane of its sketch up to the bodies ([rib.md](rib.md)); a rib normal to its sketch would be a thin Extrude up to the next body.

**Translation:** `hasOffset` with `offsetDistance` d: o = d, with `offsetOppositeDirection` o = −d; `hasSecondDirectionOffset` with the fields of the second direction is the offset of the second side and acts only with `hasSecondDirection`. At an end without an object (blind, symmetric, through all) the switch has no effect.

## Open points

- **Offset surface as the end**: not built; CADFS moves the object.
- **Draft along an oblique direction**: not built (`DraftOblique`); the operation builds the draft only along the normal.
- **Direction in the UI**: the page selects an edge, a line or a circle of a sketch, a face or a plane; only the translator sets a sketch as the direction (the 3D view does not offer sketches for selection).
- **Oblique groups that still fail**: 00324564 (cut through all on two sides along the oblique direction: `Check.EdgeTooShort`), 00056282 (now fails earlier at an extrude up to a plane in the plane of the sketch, `EndPlaneNotAhead` with −1.5 · 10⁻¹⁴), 00908503 (`Timeout` after the oblique extrude).

- **A loop that closes in a ridge, and edges that vanish at a height without a closed form.** The rule (section 2, "A loop that closes") is built where a point remains. In CADFS a rectangle ends as a hip roof with a ridge. An arc beside a sharp corner and a line beside a corner that bends vanish where a conic meets a line or another conic. Both fail cleanly with `DraftCollapses`.
- **Through All with draft inward** reaches up to the diagonal of the box of the bodies; a draft inward closes the profile there earlier than necessary. Shortening the reach of a side through all to the far side of the box along the side would be a rule for all extrudes through all.
- From: Surface/Face/Plane and From: Vertex (start plane at an object) are not built; four parts of the library need them (second direction up to an object on the side of the first).
- **Draft over ellipses and splines** is built where such a curve is alone in its loop or joins its neighbours tangentially (section 2). A sharp corner beside one needs as its side edge the curve in which the swept ruling meets the surface of the neighbour, an intersection without a closed form whose existence over the height (the two moved edges keep crossing) is to be proven as the discriminant proves it for the conics; until then `Unsupported`. No part of the corpus of the earlier application has one.
- A draft together with a start offset from the second direction of CADFS: its neutral plane is the sketch, not the start plane; not translated.

## History

- 11-22: start offset built. The 75 parts that were rejected with "extrude second direction on the side of the first": 51 correct, 5 built with deviation, 5 fail at later features, 1 reference, 1 translation, 12 not translated for other reasons (4 of them the second direction up to an object).
- 11-22: draft built. The 105 parts with `hasDraft` or `hasSecondDirectionDraft` as the first reason: 46 correct, 2 built with deviation, 30 failed (15 `DraftCollapses`, see above; 2 ellipses; the rest later features), 1 bug, 1 translation (an angle from `atan`, which the reader does not compute), 25 not translated for other reasons (13 `shell`). The direction is shown: default outward, `draftPullDirection` inward, likewise for the second direction (00132029); cuts (`REMOVE`) like new bodies (00812539, 00878171); Symmetric pulls both halves away from the plane of the sketch (00568407).
- 11-22: loops that close in a point built (cone and pyramid apex, hole that closes up); on main with shell and splines. The 180 parts of both blocks: 113 correct (start offset 54 of 75, draft 59 of 105), 7 built with deviation, 33 failed, 1 bug, 2 reference, 3 translation, 21 not translated for other reasons. Under the draft, 3 still fail at `DraftCollapses` (ridge, individual edges), 1 at `DraftCrosses`, 2 at ellipses; the bug is a check after a later cut (00365458, edges 2·10⁻⁵ beside their surface).
- 11-22: direction of the extrude and offset at the end built (sections 7 and 8). The 12 parts with `hasOffset` or `hasSecondDirectionOffset` as the first reason: 8 correct (00323958, 00627673, 00629112, 00690527, 00701250, 00947906, 00958368, 00959511), 4 with a different first reason (00603367 profile of a face that is not a plane; 00680452 `booleanBodies offset`; 00967736 `SWEPT_EDGE`; 00872774 `a region: qUnion`). The 6 parts with oblique groups: 3 correct (00026188, 00098000, 00219753), 3 fail later (see Open points). Over the 198 parts with extrudes of several groups or an offset: 11 newly correct, 0 regressions; sample of 300 correct parts: 0 regressions. Original models (200 correct and the 17 parts above): 6 newly correct, 0 regressions; 00098000 is built there with 21 instead of 2 bodies (the reference of the original model unites them).
