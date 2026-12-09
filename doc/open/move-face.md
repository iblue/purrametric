# Move Face

Status: draft, not signed off.

This document specifies the feature Move Face (in German "Fläche verschieben", in the earlier application `moveFace`): Faces of a solid moved along their normals by a distance, the Faces around them following. It is a local face operation; the rule, the decision of Edges and Vertices and the regularization are in [local-face-operations.md](local-face-operations.md).

## Goal

The Faces chosen move by a distance out of the material (the solid grows) or into it (it shrinks), every Face around them grows or is cut back to meet them, and nothing else changes. Every part of the earlier application with a `moveFace` opens with the shape it had there.

## Principle

**Rule: every chosen Face is replaced by its offset by the distance d along its normal, out of the material, or into it with `flip`; every other Face keeps its Surface. The result is the local operation with these maps: the offset of the solid with the distance d on the chosen Faces and 0 on all others.**

This is exactly the offset O of Hollow with other distances ([hollow.md](../hollow.md), Principle): Hollow keeps the difference of the solid and O, Move Face keeps O. So the operation exists (`OperationsWorld::offset_solid`), and every case follows from its tables, without a rule of Move Face:

| Situation | Result | From |
|---|---|---|
| a Face moved, its neighbours at an angle to it | the neighbours grow (moved out of the material at a convex Edge) or are cut back to the new Edge | sharp Edges |
| a Face and the Faces tangent to it all chosen | they move together, the smooth Edges between them are images | images agree |
| a Face moved, a tangent neighbour not chosen | a step Face `Side(Edge)` between the old Edge and its image, on the ruled Surface along the common normal | step |
| a hole wall moved out of the material | the hole narrows (the material lies outside the Cylinder) | the offset of the Cylinder |
| a hole wall moved by its radius or more | the hole closes: in the decomposition at features at inner Loops the hole is a depression whose image is empty, and the result is the solid without it | [hollow.md](../hollow.md), features at inner Loops |
| a moved Face runs into a boss or a hole beside it | the regularization: decomposition, then the Boolean | [local-face-operations.md](local-face-operations.md#regularization) |
| a narrow neighbour runs out entirely (a chamfer whose two Edges meet) | it vanishes, and the Faces around close over it | Faces that vanish ([hollow.md](../hollow.md#faces-that-vanish)) |
| a neighbour runs out partly | `Operation.Offset.Collapses` until the skin builds it | [local-face-operations.md](local-face-operations.md#open-points), item 1 |
| a Face moved into the material beyond the opposite Face (a plate thinner than d) | nothing is left: `Parameter.NothingLeft` | the offset is empty |
| the offset falls into several solids | several Bodies, all with the name of the solid, which the namer distinguishes as pieces | the namer of `pm-features` (bodies) |
| a Surface with no offset at d over the Face (a Cone beyond its apex, a Torus beyond its tube) and no Faces around that close over it | `Operation.Offset.SurfaceEnds` | the skin |

**Distance and side.** The distance is positive; `flip` moves into the material. The earlier application took a signed distance and a flip; the translation folds both into the side (section "Translation of old files").

## Feature definition

**Parameters.**

| Parameter | Type | Meaning | Valid |
|---|---|---|---|
| `faces` | `Vec<Reference>` | the Faces to move | at least one (precondition of the constructor); each resolves (`Need::Many`) to Faces of solids |
| `distance` | `f64`, mm | how far | finite, above 0 |
| `flip` | `bool` | into the material instead of out of it | – |

A new feature on the page: the Faces of solids in the selection, `distance` = `DEFAULT_MOVE_DISTANCE` (1 mm, the default of the earlier application), `flip` off.

**Header and token.** `MoveFaceFeature` in `pm-features`, module `move_face`, with a `FeatureHeader` (name `MoveFace n` from `Part::new_feature_name(Token::MoveFace)`; the token exists, value 19, unused so far) and `Feature::MoveFace`.

**Regeneration.** Resolve the Faces; group them by Body; per Body `offset_solid(body, |f| FaceImage::offset(if chosen(f) { ±distance } else { 0 }), name)`, where the sign is that of the side; plan all Bodies, then each result replaces its Body under its name. An empty result fails with `NothingLeft`.

**Names.** Every Face keeps its name (`SkinCell::Face(source)` gives `source`), a step Face is `Side(Edge)` (`SkinCell::Step`), the result carries the name of the Body (`SkinCell::Body`); new Edges and Vertices get their names from the namer.

**Suppression and rollback.** Suppressed or rolled back, the feature does nothing; the moved Faces keep their names, so the references of later features resolve with and without it.

**Protocol and file.** `FeatureSpec::MoveFace { faces, distance, flip }` in `pm-protocol`; `FeatureFile::MoveFace { name, suppressed, faces, distance, flip }` in `pm-api`, `flip` written only when true.

## Algorithm

1. Resolve the Faces; a Face of a sheet fails with `NotSolid`.
2. Per Body the map: `FaceImage::offset(s · distance)` on the chosen Faces with s = +1 out of the material and −1 with `flip`, measured along the normal the Face faces; `FaceImage::offset(0)` elsewhere.
3. Per Body `offset_solid` ([local-face-operations.md](local-face-operations.md#new-or-changed)); an empty list of solids is `NothingLeft`.
4. Every result replaces its Body under its name, after all Bodies are planned.

**New functions.** None in the operations: Move Face is a caller of `offset_solid`. In `pm-features`: `MoveFaceFeature` and the mapping of `SolidOffsetError` (as Hollow's); `ParameterError::NothingLeft { body }`.

**Tolerances.** The distance is a parameter as given: above 0 by `compare_exact` with the reason "a length as given against 0", as every length of a feature (`LengthNotPositive`). Everything else is the shared rule ([local-face-operations.md](local-face-operations.md#tolerances)) and the skin.

## Contracts

| Error | Data | When |
|---|---|---|
| `Reference` | the index | a Face does not resolve |
| `Parameter.LengthNotPositive` | the distance | not above 0 or not finite |
| `Parameter.NotSolid` | the Body | a Face of a sheet |
| `Parameter.NothingLeft` (new) | the Body | the moved Faces leave nothing of the solid |
| `Operation.Offset.*` | the objects of the skin | the local operation fails ([local-face-operations.md](local-face-operations.md#contracts)) |
| `Operation.Boolean.*` | – | the Boolean of a decomposition fails |

## Costs

Those of the local operation ([local-face-operations.md](local-face-operations.md#costs)); nothing of its own.

## UI

- **Module** `app/packages/ui/src/features/move-face-feature.tsx`, `MOVE_FACE_FEATURE`, registered in `features/registry.ts`; group `modify`, on the features tab.
- **Page** (section `moveFace.section`): the Faces to move (`SelectionBox`, kind `face`, only Faces of solids, hint `moveFace.facesHint`); the distance (`MeasureField`, unit length, `moveFace.distance`, marked invalid on `Parameter.LengthNotPositive`); the reversal (`DirectionToggle`, `moveFace.reverse`) with the hint `moveFace.reverseHint`.
- **Preview:** the ghost preview with its modes (`ghostPreview`), as Hollow.
- **Complete** when at least one Face is chosen.

**i18n keys** (en; de):

| Key | en | de |
|---|---|---|
| `tip.moveFace` | Move faces of a solid along their normals by a distance; the faces around them follow. | Flächen eines Volumenkörpers entlang ihrer Normalen um einen Abstand verschieben; die Flächen daneben folgen. |
| `moveFace.section` | Move face | Fläche verschieben |
| `moveFace.faces` | Faces to move | Zu verschiebende Flächen |
| `moveFace.facesHint` | Pick faces of solids. | Flächen von Volumenkörpern wählen. |
| `moveFace.distance` | Distance | Abstand |
| `moveFace.reverse` | Into the material | Ins Material |
| `moveFace.reverseHint` | Off: the faces move outward and add material. On: they move inward and remove it. | Aus: Die Flächen gehen nach außen und fügen Material hinzu. Ein: Sie gehen nach innen und nehmen es weg. |
| `error.Parameter.NothingLeft` | Moving the faces leaves nothing of {o0}. | Nach dem Verschieben der Flächen bleibt von {o0} nichts übrig. |

`token.MoveFace` exists (Move face, Fläche verschieben).

## Translation of old files

The translator of old part files (today `pm-testing`, module `fwpart`) gets `"moveFace" => self.move_face(f)`. Every field:

| Old field | In the earlier application | Translated |
|---|---|---|
| `id`, `name`, `num`, `suppressed`, the document's `rollback` | key, display name, number, suppression, rollback | as for every feature |
| `faces` | names of Faces | `Builder::faces` per name, by the points of the block `located` |
| `distance` | mm, signed, default 0; positive adds material | `distance` = \|distance\|; an expression is not translated |
| `flip` | negates the distance | `flip` = old `flip` XOR (old distance below 0) |

An old distance of 0 failed there (`InvalidValue`); the translator writes no feature for it, and the failed feature is suppressed as every failed one.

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
| the same moved 5 and 6 | the hole closes, volume 32000, no hole Face |
| block 40 × 40 × 20 with one vertical Edge rounded R5, the side next to the round moved 1 | a step Face `Side(Edge)` between the old Edge and its image; volume 31892.699 + 700 = 32592.699 |
| the same with the round and the other side chosen too | no step; the round grows to R6 |
| plate 40 × 40 × 2, its top moved 3 with `flip` | `NothingLeft` with the plate |
| two Faces of one Body, one of another Body | both Bodies changed, each replaced under its name |
| a Face of a sheet | `NotSolid` |

**Part tests** (`kernel/parts/move-face`): the cases above as parts, and the translated fixtures of the earlier application (`earlier-<fixture>`), each with the earlier volume in its description: `pipe-moved-end` (75653.288), `pipe-filleted-end` (75402.271), `pipe-tee` (81971.854), `move-face-of-a-sphere-wedge-off-its-poles-105105` (53466.36), `fillet-boss-round-end-and-side-185122` (179261.232), `fillet-boss-side-past-round-end-185345` (178130.832), `fillet-concave-taller-than-its-boss-122333` (180359.665), `fillet-corner-rounds-down-into-a-big-round-190639` (146522.451), `fillet-large-round-through-boss-185536` (147123.99), `fillet-mitre-at-a-sharp-third-edge-011322` (59856.01), `hole-and-cut-through-a-blend-beside-its-torus-piece-011322` (54986.448), and the tutorial part `tut-moveHole`.

**Comparison checks** (for the user to run; none run here):

| # | Part and feature | Measure | Decides |
|---|---|---|---|
| M1 | block 40 × 40 × 20 with one vertical Edge rounded R5; Move Face, Offset 1 outward, of the side next to the round only | builds with a step Face (volume 32592.699), builds otherwise (which shape), or refuses | a step at a tangent neighbour |
| M2 | block 40 × 40 × 20 with a through hole Ø10; Move Face, Offset 1 of the hole wall towards its axis | Ø8, volume 30994.690 | the side of the material at holes |
| M3 | the same with 5 and with 6 | builds (no hole, 32000) or refuses | a hole that closes |
| M4 | block 40 × 40 × 20 with a chamfer 1 × 1 on a top Edge; Move Face, Offset 2 of the top into the material | builds without the chamfer (volume 28800), or refuses | a Face that vanishes |
| M5 | Move Face of the types Translate and Rotate on a boss | the shapes | the stage of rigid motions |

## Open points

1. **A step at a tangent neighbour (M1).** The earlier application refused it and asked for the tangent neighbours to be chosen. By the rule it is a step Face, which the skin builds for Hollow.
2. **Holes that close and Faces that vanish (M3, M4).** Recommendation: keep the rule's result unless the user decides otherwise after the checks.
3. **Translate and Rotate (M5).** The rigid motion row of the table of images ([local-face-operations.md](local-face-operations.md#the-image-of-a-face)): the Face onto its Surface moved, shift 0, distance 0. Recommendation: a parameter `kind` (`Offset`, `Translate { vector }`, `Rotate { axis, angle }`) in a later stage; the file then writes `kind` only when it is not `Offset`, so files of this stage load unchanged.
4. **Several distances in one feature.** Recommendation: none, until a part needs it.
5. **Faces of sheets** ([local-face-operations.md](local-face-operations.md#open-points), item 2).
