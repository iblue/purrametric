# Move Face

Status: signed off, built. Rounds and chamfers beside a moved Face follow it by the rule of [local-face-operations.md](local-face-operations.md#rounds-and-chamfers), built with all four of its stages: rounds of a constant circle or conic and chamfers, also rings around a closed Edge, rounds with a course along an open run or around a closed one, and the corner Faces and end Faces they make are taken out and built again, a round that stands on another round taken out before it and built again after it (Layers, not yet signed off), a round over several pairs of supports taken out and built again as one chain (Chains, not yet signed off); what stays in the way is refused (`Operation.Offset.BlendInTheWay`), as the table of the rule lists. The drag handle of the distance is built.

This document specifies the feature Move Face (in German "Fläche verschieben", in the earlier application `moveFace`): Faces of a solid moved along their normals by a distance, the Faces around them following. It is a local face operation; the rule, the decision of Edges and Vertices and the regularization are in [local-face-operations.md](local-face-operations.md).

## Goal

The Faces chosen move by a distance out of the material (the solid grows) or into it (it shrinks), every Face around them grows or is cut back to meet them, and nothing else changes. Every part of the earlier application with a `moveFace` opens with the shape it had there.

## Principle

**Rule: every chosen Face is replaced by its offset by the distance d along its normal, out of the material, or into it with `flip`; every other Face keeps its Surface. The result is the local operation with these images: the offset of the solid with the distance d on the chosen Faces and 0 on all others, with the rule of rounds and chamfers of the local operations: a blend beside what changes is taken out and built again on the result with its cross section, and a chosen blend gets no offset of its own.**

Without its blends this is exactly the offset O of Hollow with other distances ([hollow.md](hollow.md), Principle): Hollow keeps the difference of the solid and O, Move Face keeps O. So the operation exists (`OperationsWorld::local_operation`, which takes the blends out, calls `offset_solid` and builds them again), and every case follows from its tables, without a rule of Move Face.

### Cases

| Situation | Result | From |
|---|---|---|
| a Face moved, its neighbours at an angle to it | the neighbours grow (moved out of the material at a convex Edge) or are cut back to the new Edge | sharp Edges |
| a Face and the Faces tangent to it all chosen | they move together, the smooth Edges between them are images | images agree |
| a Face moved, a tangent neighbour not chosen that is no blend (the Cylinder of an arc of the profile) | a step Face `Side(Edge)` between the old Edge and its image, on the ruled Surface between the two | step |
| a Face moved beside a round a Fillet made (on an Edge of the Face, or capping it) | the round is taken out, the Face moves on the sharp solid, and the round is built again on the Edge between its supports, with its radius and its name: it follows the Face, no step | [local-face-operations.md](local-face-operations.md#rounds-and-chamfers), rule 1 |
| a round chosen with its supports | the supports move, the round is built again with its radius: its own offset is not applied | rule 2 |
| only rounds or chamfers chosen (on a solid) | `Parameter.OnlyBlends` with the Faces: their size is changed in their feature | rule 2 |
| rounds that meet a round taken out in a mitre | taken out and built again with it | rule 3 |
| a chamfer beside a moved Face | the same as a round: taken out and built again on the Edge between its supports, each offset at the support it was at; a Face that only caps it is no support, and the chamfer stays and grows up to it | rule 1, what the Body records |
| a ring round (around the rim or the foot of a boss) beside a moved Face | taken out as a closed sharp Edge and built again around the new one | rule 1 |
| rounds that meet in a corner Face (a corner of a part rounded all around), or a round that ends in an end Face | taken out with the corner or end Face and built again: the corner and the end Face keep their names | rule 3, step 4 |
| a round with a course around a closed run (the rim of a boss) beside a moved Face | taken out as a ring with a Vertex on its sharp Edge where the run closes, and built again from the image of that Vertex by its control places at the same shares; each Face keeps its name | A course on a closed run ([local-face-operations.md](local-face-operations.md#rounds-and-chamfers)) |
| a round that stands on another round beside a moved Face (a round on the Edge where a round meets the top, on along the top Edges beside it) | the upper round is taken out first, then the lower; the Face moves on the sharp solid, and the lower round is built again first, then the upper, each under its name | Layers ([local-face-operations.md](local-face-operations.md#rounds-and-chamfers)) |
| rounds that stand on each other in a ring | `Operation.Offset.BlendInTheWay` with a round of the ring | Layers |
| a round that runs over several pairs of supports, also with several Faces on one pair or over two Edges between the same pair (the round of 10 over the mitres of the rounds of 6 at the foot of a column and the rim between them, report 2026-12-10-180655) | taken out as one chain of bands read in one direction, the Faces on one pair one band; built again on the one path of its Edges in the result, every Face under its name | Chains ([local-face-operations.md](local-face-operations.md#rounds-and-chamfers), stage 6, not yet signed off) |
| a round whose supports share another Edge that the path of its chain does not tell apart, or an end of rounds with fewer than three supports and no Edge that arrives | `Operation.Offset.BlendInTheWay` with the blend | the table of the rule |
| the supports of a round no longer meet once moved (the Edge it rounded is gone) | the round is gone with its Edge | The Edge of a blend in the result |
| the Edge a round stood on opens, closes, splits or comes to lie in two solids | the round is built on every Edge between its supports | The Edge of a blend in the result |
| a round no support of which moves (it only ends at a moved Face, or lies away from it) | it stays a Face, and one that ends at the moved Face grows or is cut with it; where the solid with it has no image, such rounds are taken out and built again like a round on a moved Face, first those at the moved Faces, then all | The blends left in the solid |
| the round does not fit its new Edge | `Operation.Offset.Blend` with the round | |
| a hole wall moved out of the material by less than its radius | the hole narrows (the material lies outside the Cylinder); the floor of a blind hole is cut back to the new wall | the offset of the Cylinder, sharp Edges |
| a moved Face runs into a boss or a hole beside it | the regularization: decomposition, then the Boolean | [local-face-operations.md](local-face-operations.md#regularization) |
| a Face of a feature that stands on a Face reaching beyond its Loops, or that Face, moved so that where the feature meets the rest changes (a column standing in a ball: its end moved past where it enters the ball, its start or side moved over the ball or off it, the ball moved over the start or off the column: reports 2026-12-10-180316 to -180511) | the solid without the feature and the feature, closed by its own Faces, each with its Face moved, united: the Boolean finds every Edge between them anew; where they part, two solids | [local-face-operations.md](local-face-operations.md#the-solid-taken-by-its-features) |
| a narrow neighbour with one Loop of three to five Edges that is no blend runs out entirely (a narrow Face of the profile whose two long Edges meet) | it vanishes, and the Faces around close over it | Faces that vanish ([hollow.md](hollow.md#faces-that-vanish)) |
| a band between two rings that is no blend keeps no region once moved or beside a moved Face (the chamfer of a bore in the profile of a sleeve, its top raised past it: report 2026-12-09-184437) | it vanishes, and the Faces across its two rings meet in one ring Edge (the raised top and the bore) | Faces that vanish ([local-face-operations.md](local-face-operations.md#faces-that-vanish)) |
| the Boolean of decomposed pieces leaves nothing | `Parameter.NothingLeft` | an empty list from `offset_solid` |
| the offset falls into several solids (by the Boolean of decomposed pieces) | several Bodies, all with the name of the solid, which the namer distinguishes as pieces | the namer of `pm-features` |
| a Surface with no offset at d over the Face (a Cone beyond its apex, a Torus beyond its tube) and no Faces around that close over it | `Operation.Offset.SurfaceEnds` | the skin |

**What the rule gives and this stage does not build.** The rule (w ≥ 1) defines these results; the skin fails with the object that shows it, for every operation on it ([local-face-operations.md](local-face-operations.md#what-the-rule-gives-and-the-skin-does-not-build)):

| Situation | By the rule | Today |
|---|---|---|
| a hole wall moved out of the material by its radius or more | the hole closes | `Operation.Offset.SurfaceEnds` with the wall: the top and the bottom across its rings do not meet, and that each covers its own ring is not built ([local-face-operations.md](local-face-operations.md#faces-that-vanish)) |
| a Face moved into the material beyond the opposite Face (a plate thinner than d) | nothing is left | `Operation.Offset.Collapses` with an Edge of a side |
| a Face moved past a boss standing on it or past the floor of a pocket in it | the boss or the pocket drops out | `Operation.Offset.LoopsPass` with a Face of the boss or the pocket |
| a neighbour runs out partly | two Faces exchange their neighbours | `Operation.Offset.Collapses` with the Edge |

**Distance and side.** The distance is positive; `flip` moves into the material. The earlier application took a signed distance and a flip; the translation folds both into the side (section "Translation of old files").

## Feature definition

**Parameters.**

| Parameter | Type | Meaning | Valid |
|---|---|---|---|
| `faces` | `Vec<Reference>` | the Faces to move | at least one (precondition of the constructor); each resolves (`Need::Many`) to Faces of solids |
| `distance` | `f64`, mm | how far | finite, above 0 |
| `flip` | `bool` | into the material instead of out of it | – |

A new feature on the page: the Faces of solids in the selection, `distance` = `DEFAULT_MOVE_DISTANCE` (1 mm, the default of the earlier application), `flip` off.

**Header and token.** `MoveFaceFeature` in `pm-features`, module `move_face`, with a `FeatureHeader` (name `MoveFace n` from `Part::new_feature_name(Token::MoveFace)`; the token exists, value 19, unused so far) and `Feature::MoveFace`. The token `OffsetFace` (18), which also exists unused, stays unused: Offset is a type of Move Face, and the types Translate and Rotate join it under the one feature (open point 3).

**Regeneration.** Resolve the Faces; group them by Body; per Body `offset_solid(body, |f| if chosen(f) { FaceImage::offset(±distance) } else { FaceImage::identity() }, name)`, where the sign is that of the side; plan all Bodies, then each result replaces its Body under its name. An empty result fails with `NothingLeft`.

**Names.** Every Face keeps its name (`SkinCell::Face(source)` gives `source`), a step Face is `Side(Edge)` (`SkinCell::Step`), the result carries the name of the Body (`SkinCell::Body`); new Edges and Vertices get their names from the namer.

**Suppression and rollback.** Suppressed or rolled back, the feature does nothing; the moved Faces keep their names, so the references of later features resolve with and without it.

**As a seed of a pattern or a mirror** ([pattern.md](pattern.md), sections 8 and 17): its Faces follow rules 2 and 3 there, a reflection reverses nothing (the distance is a magnitude along the normal of a Face), and like a Fillet it is patterned only together with the feature that makes its Faces.

**Protocol and file.** `FeatureSpec::MoveFace { faces, distance, flip }` in `pm-protocol`; `FeatureFile::MoveFace { name, suppressed, faces, distance, flip }` in `pm-api`, `flip` written only when true.

## Algorithm

1. Resolve the Faces; a Face of a sheet fails with `NotSolid`.
2. Per Body the images: `FaceImage::offset(s · distance)` on the chosen Faces with s = +1 out of the material and −1 with `flip`, measured along the normal the Face faces; `FaceImage::identity()` elsewhere.
3. Per Body `local_operation` with the chosen Faces of the Body ([local-face-operations.md](local-face-operations.md#new-or-changed), change 9); an empty list of solids is `NothingLeft`.
4. Every result replaces its Body under its name, after all Bodies are planned.

**New functions.** None in the operations of its own: Move Face is a caller of `local_operation`, as Draft is. In `pm-features`: `MoveFaceFeature`, its failures through the mapping it shares with Draft and Hollow (`local_face`), `ParameterError::NothingLeft { body }` and `ParameterError::OnlyBlends { faces }`, and `MoveFaceFeature::parameter_locations` for the drag handle.

**Tolerances.** The distance is a parameter as given: finite and above 0 by `ParameterError::check_length`, the one check of a length as given that Hollow, Thicken, Offset Surface and Extend Surface share (`LengthNotPositive`). Everything else is the shared rule ([local-face-operations.md](local-face-operations.md#tolerances)) and the skin.

## Contracts

| Error | Data | When |
|---|---|---|
| `Reference` | the index | a Face does not resolve |
| `Parameter.LengthNotPositive` | the distance | not above 0 or not finite |
| `Parameter.NotSolid` | the Body | a Face of a sheet |
| `Parameter.NothingLeft` (new) | the Body | the operation returns no solid |
| `Parameter.OnlyBlends` (new) | the chosen Faces of the Body | every chosen Face of a Body is a blend |
| `Operation.Offset.*` | the objects of the skin | the local operation fails ([local-face-operations.md](local-face-operations.md#contracts)) |
| `Operation.Offset.BlendInTheWay`, `Blend` (new) | the blend | a blend is not taken out, or it does not fit its new Edge |
| `Operation.Boolean.*` | – | the Boolean of a decomposition fails |

## Costs

Those of the local operation ([local-face-operations.md](local-face-operations.md#costs)); nothing of its own.

## UI

- **Module** `app/packages/ui/src/features/move-face-feature.tsx`, `MOVE_FACE_FEATURE`, registered in `features/registry.ts`; group `modify`, on the features tab.
- **Page** (section `moveFace.section`): the Faces to move (`SelectionBox`, kind `face`, only Faces of solids, hint `moveFace.facesHint`); the distance (`MeasureField`, unit length, `moveFace.distance`, marked invalid on `Parameter.LengthNotPositive`); the reversal (`DirectionToggle`, `moveFace.reverse`, in front of the distance) with the hint `moveFace.reverseHint` as its tooltip.
- **Preview:** the ghost preview with its modes (`ghostPreview`), as Hollow.
- **Drag handle** of the distance, as Extrude has for its length: the kernel places it (`MoveFaceFeature::parameter_locations`), the module reads and writes the number (`MOVE_FACE_MEASURES`, a length above 0). **Rule:** one handle, on the line from the inner point of the first chosen Face (the first hit of the first reference, the Face the user picked first) along its normal out of the material, against it with `flip`. The value 0 lies on the Face, and the knob at the distance is where that point of the Face moves to, so the knob rides on the moved Face. Only the first Face carries it: the feature has one distance, which every chosen Face moves by.
- **Complete** when at least one Face is chosen.

**i18n keys** (the English texts; the German dictionary gets its entries when the feature is built):

| Key | Text |
|---|---|
| `tip.moveFace` | Move faces of a solid along their normals by a distance; the faces around them follow. |
| `moveFace.section` | Move face |
| `moveFace.faces` | Faces to move |
| `moveFace.facesHint` | Pick faces of solids. |
| `moveFace.distance` | Distance |
| `moveFace.reverse` | Into the material |
| `moveFace.reverseHint` | Off: the faces move outward and add material. On: they move inward and remove it. |
| `error.Parameter.NothingLeft` | Nothing of {o0} is left. |
| `error.Parameter.OnlyBlends` (shared with Draft) | {objects} are rounds or chamfers, which follow the faces they stand on and are not moved or drafted themselves. Choose the faces beside them, or change the size in the fillet or chamfer. |
| `error.Operation.Offset.BlendInTheWay` (shared) | {o0} cannot yet be taken out and built again on the changed faces, so they are not changed. |
| `error.Operation.Offset.Blend` (shared) | {objects} cannot be built again on the changed faces: they no longer fit there. |

`token.MoveFace` exists.

## Translation of old files

The translator of old part files (today `pm-testing`, module `fwpart`) gets `"moveFace" => self.move_face(f)`. Every field:

| Old field | In the earlier application | Translated |
|---|---|---|
| `id`, `name`, `num`, `suppressed`, the document's `rollback` | key, display name, number, suppression, rollback | as for every feature |
| `faces` | names of Faces | `Builder::faces` per name, by the points of the block `located` |
| `distance` | mm, signed, default 0; positive adds material | `distance` = \|distance\|; an expression is refused, as the translator refuses every expression until [variables.md](variables.md) is built (the sign of an expression is then that of its value at translation) |
| `flip` | negates the distance | `flip` = old `flip` XOR (old distance below 0) |

An old distance of 0 failed there (`InvalidValue`); the translator writes the feature with the distance 0, which fails with `Parameter.LengthNotPositive` as it failed there, and a failed feature that others follow is suppressed as every failed one.

**Old errors.** A feature the old regeneration failed is suppressed by the translator when features follow it. For comparison:

| Old code | New |
|---|---|
| `NoFaces` | precondition of the constructor; no feature written |
| `MissingReference` | `Reference` |
| `InvalidValue` | `Parameter.LengthNotPositive` |
| `OffsetUnsupported` | `Operation.Offset.SurfaceEnds`, or built (the skin offsets every Surface kind with an offset) |
| `MoveFaceFailed` (among others a tangent neighbour not chosen) | built by the rule (a step Face), or `Operation.Offset.*` |

## Tests

**Operation tests** (`pm-operations`, through `offset_solid`) and **feature tests** (`pm-features`), volumes by hand:

| Case | Expected |
|---|---|
| block 20 × 10 × 10, its top moved 5 | 20 × 10 × 15, volume 3000; the four sides grew, their names kept |
| the same with `flip` | volume 1000 |
| a side of the block moved 2 | 22 × 10 × 10, volume 2200 |
| block 40 × 40 × 20 with a through hole Ø10, the hole wall moved 1 out of the material | hole Ø8, volume 32000 − 320π = 30994.690 |
| the same moved 5 and 6 | `Operation.Offset.SurfaceEnds` with the wall (by the rule the hole closes; the test fixes the clean failure until the skin builds it) |
| block 40 × 40 × 20 with a blind hole Ø10 of depth 10, the hole wall moved 1 out of the material | hole Ø8 with its floor cut back, volume 32000 − 160π = 31497.345 |
| cube of 10 with the three Edges at a corner rounded by 2, the top moved 3 out of the material | the rounds and the corner Face built again under their names: 1300 − 27(4 − π) − 8(1 − π/6) = 1273.012 |
| plate 110 × 210 × 10 rounded by 2 on every Edge, the top moved 3 out of the material | the plate of 13 rounded on every Edge, every corner Face under its name: 299167.315 |
| block 40 × 40 × 20 with a through hole Ø10 whose rim is chamfered 1 × 1, the top and the chamfer moved d | by 2 the chamfer narrows to the width 3 − 2√2; by 3, and by 1 + √2, where its rings fall together, it drops out and the raised top meets the bore in a sharp ring: (1600 − 25π)(20 + d), one Face fewer |
| block 40 × 40 × 20 with one vertical Edge rounded R5, the side next to the round moved 1 | the round follows: 40 × 41 × 20 less the round R5, volume 32800 − 107.301 = 32692.699, seven Faces, the round under its name; the same as the sharp block moved, then rounded |
| the same with the round and the other side chosen too | no step; the round keeps R5 on the Edge at (41, 41): 33620 − 107.301 = 33512.699 |
| the round alone | `Parameter.OnlyBlends` with the round |
| block 20 × 10 × 5 with a slot profile (two half circles joined by lines), the side y = 0 moved 1 | the half Cylinders are no blends: two step Faces `Side(Edge)`; 5 · (200 + 25π) + 100 |
| block 40 × 40 × 20 with its vertical Edge at (40, 40) rounded R5 and the Edge of that round on the top rounded R2, on along the top Edges beside it; the side x = 40 moved 1 | both rounds built again under their names, the round of 5 first: the same as the block 41 × 40 × 20 rounded so (`pm-operations`) |
| a ball of radius 30 and a column of radius 18 standing in it, the Edges where its side and its start enter the ball rounded R6, a mitre of those rounds rounded R10 on over the rim to the other mitre; the start moved 4 | the rounds built again, the R10 as one chain of five bands, every Face under its name: the same as the longer column rounded so (`pm-operations`) |
| block 40 × 40 × 20 with a chamfer 1 × 1 on a top Edge, its top moved 2 with `flip` | the chamfer is built again on the new Edge, 40 × 40 × 18 less the chamfer, 28780 |
| the drag handle of the top of a block moved 2 | one location of the distance on the line from a point inside the top along +z (−z with `flip`), the point at the distance 2 above it |
| plate 40 × 40 × 2, its top moved 3 with `flip` | `Operation.Offset.Collapses` (by the rule nothing is left) |
| block 40 × 40 × 20 with a hole Ø10 whose axis lies 7 from a side, that side moved 3 with `flip` | the wall runs into the hole: decomposed, the hole subtracted from the moved block; volume by hand |
| two Faces of one Body, one of another Body | both Bodies changed, each replaced under its name |
| the ball of radius 30 about (−30, 0, 0) united with the column of radius 18 about the axis through (3, 0, 0) along −y, 60 long (`blend_tests::ball_and_column`): the end moved by 42 into the material, the start by 10 out of it, the ball by 23 out and by 19 into it, the side by 46 out and by 17 into it | each the same as the ball and the column built apart, the Face moved on its own primitive and the two united (faces, edges, vertices and volume): 4, 6, 4; 4, 4, 2; 3, 2, 0; two solids, the ball of radius 11 (1, 0, 0) and the column (3, 2, 0); 4, 4, 2 with π · 64² · 60 + half the ball; two solids, the column of radius 1 (3, 2, 0) and the ball (`local_face_tests`) |
| two balls united, the smaller moved into the material off the other | two balls, each a feature of the other, one decomposition |
| a Face of a sheet | `NotSolid` |

**Part tests of the reports** (`kernel/parts/bugs/report-1803…`, `-1804…`, `-1805…`): the six reports of 2026-12-10 of a column standing in a ball, each against the general case of the plan of the Move Face reports.

**Part tests** (`kernel/parts/move-face`): the cases above as parts, and the translated fixtures of the earlier application (`earlier-<fixture>`), each with the earlier volume in its description: `pipe-moved-end` (75653.288), `pipe-filleted-end` (75402.271), `pipe-tee` (81971.854), `move-face-of-a-sphere-wedge-off-its-poles-105105` (53466.36), `fillet-boss-round-end-and-side-185122` (179261.232), `fillet-boss-side-past-round-end-185345` (178130.832), `fillet-concave-taller-than-its-boss-122333` (180359.665), `fillet-corner-rounds-down-into-a-big-round-190639` (146522.451), `fillet-large-round-through-boss-185536` (147123.99), `fillet-mitre-at-a-sharp-third-edge-011322` (59856.01), `hole-and-cut-through-a-blend-beside-its-torus-piece-011322` (54986.448), and the tutorial part `tut-moveHole`. The cases are built; the translated fixtures are not, because the files of the corpus carry no block `located` yet, without which the translator finds no Face.

**Comparison checks** (for the user to run; none run here):

| # | Part and feature | Measure | Decides |
|---|---|---|---|
| M1 | block 40 × 40 × 20 with one vertical Edge rounded R5; Move Face, Offset 1 outward, of the side next to the round only | the round follows (volume 32692.699, the rule of rounds), builds with a step Face (32592.699), or refuses | a round beside a moved Face |
| M2 | block 40 × 40 × 20 with a through hole Ø10; Move Face, Offset 1 of the hole wall towards its axis | Ø8, volume 30994.690 | the side of the material at holes |
| M3 | the same with 5 and with 6 | builds (no hole, 32000) or refuses | a hole that closes |
| M4 | block 40 × 40 × 20 with a chamfer 1 × 1 on a top Edge; Move Face, Offset 2 of the top into the material | the chamfer is built again (volume 28780), builds without it (28800), or refuses | a chamfer on a moved Face |
| M5 | Move Face of the types Translate and Rotate on a boss, and on a Face with a tangent neighbour | the shapes | the stage of rigid motions |
| M6 | block 40 × 40 × 20 with a boss Ø10 of height 3 on its top; Move Face, Offset 5 of the top outward | builds without the boss (volume 40000), or refuses | a Face moved past a boss |

## Open points

None. Decided at the sign-off:

1. **A step at a tangent neighbour is built** where the neighbour is no blend (the Cylinder of an arc of the profile). The earlier application refused it and asked for the tangent neighbours to be chosen. A round a Fillet made is no such neighbour: it follows the moved Face.
2. **Holes that close, Faces passed over and plates that vanish** (M3, M6) are defined by the rule and not built by the skin; they fail cleanly and are left to the skin ([local-face-operations.md](local-face-operations.md#open-points), item 2).
3. **Translate and Rotate** (M5) are a later stage: a parameter `kind` (`Offset`, `Translate { vector }`, `Rotate { axis, angle }`); the file then writes `kind` only when it is not `Offset`, so files of this stage load unchanged.
4. **One distance per feature,**; the operation takes one per Face, and the feature gets several when a part needs it.
5. **Faces of sheets** are a later stage ([local-face-operations.md](local-face-operations.md#open-points), item 3).

## Links

Linked from [hollow.md](hollow.md) (Decisions), [pattern.md](pattern.md) (sections 8 and 17), [fwpart-compatibility.md](fwpart-compatibility.md) (row 4) and `README.md`.
