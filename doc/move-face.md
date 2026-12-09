# Move Face

Status: signed off, built.

This document specifies the feature Move Face (in German "Fläche verschieben", in the earlier application `moveFace`): Faces of a solid moved along their normals by a distance, the Faces around them following. It is a local face operation; the rule, the decision of Edges and Vertices and the regularization are in [local-face-operations.md](local-face-operations.md).

## Goal

The Faces chosen move by a distance out of the material (the solid grows) or into it (it shrinks), every Face around them grows or is cut back to meet them, and nothing else changes. Every part of the earlier application with a `moveFace` opens with the shape it had there.

## Principle

**Rule: every chosen Face is replaced by its offset by the distance d along its normal, out of the material, or into it with `flip`; every other Face keeps its Surface. The result is the local operation with these images: the offset of the solid with the distance d on the chosen Faces and 0 on all others.**

This is exactly the offset O of Hollow with other distances ([hollow.md](hollow.md), Principle): Hollow keeps the difference of the solid and O, Move Face keeps O. So the operation exists (`OperationsWorld::offset_solid`), and every case follows from its tables, without a rule of Move Face.

### Cases

| Situation | Result | From |
|---|---|---|
| a Face moved, its neighbours at an angle to it | the neighbours grow (moved out of the material at a convex Edge) or are cut back to the new Edge | sharp Edges |
| a Face and the Faces tangent to it all chosen | they move together, the smooth Edges between them are images | images agree |
| a Face moved, a tangent neighbour not chosen | a step Face `Side(Edge)` between the old Edge and its image, on the ruled Surface between the two | step |
| a hole wall moved out of the material by less than its radius | the hole narrows (the material lies outside the Cylinder); the floor of a blind hole is cut back to the new wall | the offset of the Cylinder, sharp Edges |
| a moved Face runs into a boss or a hole beside it | the regularization: decomposition, then the Boolean | [local-face-operations.md](local-face-operations.md#regularization) |
| a narrow neighbour with one Loop of three to five Edges runs out entirely (a chamfer whose two long Edges meet) | it vanishes, and the Faces around close over it | Faces that vanish ([hollow.md](hollow.md#faces-that-vanish)) |
| the Boolean of decomposed pieces leaves nothing | `Parameter.NothingLeft` | an empty list from `offset_solid` |
| the offset falls into several solids (by the Boolean of decomposed pieces) | several Bodies, all with the name of the solid, which the namer distinguishes as pieces | the namer of `pm-features` |
| a Surface with no offset at d over the Face (a Cone beyond its apex, a Torus beyond its tube) and no Faces around that close over it | `Operation.Offset.SurfaceEnds` | the skin |

**What the rule gives and this stage does not build.** The rule (w ≥ 1) defines these results; the skin fails with the object that shows it, for every operation on it ([local-face-operations.md](local-face-operations.md#what-the-rule-gives-and-the-skin-does-not-build)):

| Situation | By the rule | Today |
|---|---|---|
| a hole wall moved out of the material by its radius or more | the hole closes | `Operation.Offset.SurfaceEnds` with the wall: a Face of two Loops is no gap the skin closes |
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
3. Per Body `offset_solid` ([local-face-operations.md](local-face-operations.md#new-or-changed)); an empty list of solids is `NothingLeft`.
4. Every result replaces its Body under its name, after all Bodies are planned.

**New functions.** None in the operations: Move Face is a caller of `offset_solid`. In `pm-features`: `MoveFaceFeature` and the mapping of `SolidOffsetError` (as Hollow's); `ParameterError::NothingLeft { body }`.

**Tolerances.** The distance is a parameter as given: finite and above 0 by `ParameterError::check_length`, the one check of a length as given that Hollow, Thicken, Offset Surface and Extend Surface share (`LengthNotPositive`). Everything else is the shared rule ([local-face-operations.md](local-face-operations.md#tolerances)) and the skin.

## Contracts

| Error | Data | When |
|---|---|---|
| `Reference` | the index | a Face does not resolve |
| `Parameter.LengthNotPositive` | the distance | not above 0 or not finite |
| `Parameter.NotSolid` | the Body | a Face of a sheet |
| `Parameter.NothingLeft` (new) | the Body | the operation returns no solid |
| `Operation.Offset.*` | the objects of the skin | the local operation fails ([local-face-operations.md](local-face-operations.md#contracts)) |
| `Operation.Boolean.*` | – | the Boolean of a decomposition fails |

## Costs

Those of the local operation ([local-face-operations.md](local-face-operations.md#costs)); nothing of its own.

## UI

- **Module** `app/packages/ui/src/features/move-face-feature.tsx`, `MOVE_FACE_FEATURE`, registered in `features/registry.ts`; group `modify`, on the features tab.
- **Page** (section `moveFace.section`): the Faces to move (`SelectionBox`, kind `face`, only Faces of solids, hint `moveFace.facesHint`); the distance (`MeasureField`, unit length, `moveFace.distance`, marked invalid on `Parameter.LengthNotPositive`); the reversal (`DirectionToggle`, `moveFace.reverse`, in front of the distance) with the hint `moveFace.reverseHint` as its tooltip.
- **Preview:** the ghost preview with its modes (`ghostPreview`), as Hollow.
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
| block 40 × 40 × 20 with one vertical Edge rounded R5, the side next to the round moved 1 | a step Face `Side(Edge)` between the old Edge and its image; volume 31892.699 + 700 = 32592.699 |
| the same with the round and the other side chosen too | no step; the round grows to R6 |
| block 40 × 40 × 20 with a chamfer 1 × 1 on a top Edge, its top moved 2 with `flip` | the chamfer vanishes, the top meets the side in a sharp Edge: 40 × 40 × 18, volume 28800 |
| plate 40 × 40 × 2, its top moved 3 with `flip` | `Operation.Offset.Collapses` (by the rule nothing is left) |
| block 40 × 40 × 20 with a hole Ø10 whose axis lies 7 from a side, that side moved 3 with `flip` | the wall runs into the hole: decomposed, the hole subtracted from the moved block; volume by hand |
| two Faces of one Body, one of another Body | both Bodies changed, each replaced under its name |
| a Face of a sheet | `NotSolid` |

**Part tests** (`kernel/parts/move-face`): the cases above as parts, and the translated fixtures of the earlier application (`earlier-<fixture>`), each with the earlier volume in its description: `pipe-moved-end` (75653.288), `pipe-filleted-end` (75402.271), `pipe-tee` (81971.854), `move-face-of-a-sphere-wedge-off-its-poles-105105` (53466.36), `fillet-boss-round-end-and-side-185122` (179261.232), `fillet-boss-side-past-round-end-185345` (178130.832), `fillet-concave-taller-than-its-boss-122333` (180359.665), `fillet-corner-rounds-down-into-a-big-round-190639` (146522.451), `fillet-large-round-through-boss-185536` (147123.99), `fillet-mitre-at-a-sharp-third-edge-011322` (59856.01), `hole-and-cut-through-a-blend-beside-its-torus-piece-011322` (54986.448), and the tutorial part `tut-moveHole`. The cases are built; the translated fixtures are not, because the files of the corpus carry no block `located` yet, without which the translator finds no Face.

**Comparison checks** (for the user to run; none run here):

| # | Part and feature | Measure | Decides |
|---|---|---|---|
| M1 | block 40 × 40 × 20 with one vertical Edge rounded R5; Move Face, Offset 1 outward, of the side next to the round only | builds with a step Face (volume 32592.699), builds otherwise (which shape), or refuses | a step at a tangent neighbour |
| M2 | block 40 × 40 × 20 with a through hole Ø10; Move Face, Offset 1 of the hole wall towards its axis | Ø8, volume 30994.690 | the side of the material at holes |
| M3 | the same with 5 and with 6 | builds (no hole, 32000) or refuses | a hole that closes |
| M4 | block 40 × 40 × 20 with a chamfer 1 × 1 on a top Edge; Move Face, Offset 2 of the top into the material | builds without the chamfer (volume 28800), or refuses | a Face that vanishes |
| M5 | Move Face of the types Translate and Rotate on a boss, and on a Face with a tangent neighbour | the shapes | the stage of rigid motions |
| M6 | block 40 × 40 × 20 with a boss Ø10 of height 3 on its top; Move Face, Offset 5 of the top outward | builds without the boss (volume 40000), or refuses | a Face moved past a boss |

## Open points

None. Decided at the sign-off:

1. **A step at a tangent neighbour is built** (M1). The earlier application refused it and asked for the tangent neighbours to be chosen.
2. **Holes that close, Faces passed over and plates that vanish** (M3, M6) are defined by the rule and not built by the skin; they fail cleanly and are left to the skin ([local-face-operations.md](local-face-operations.md#open-points), item 2).
3. **Translate and Rotate** (M5) are a later stage: a parameter `kind` (`Offset`, `Translate { vector }`, `Rotate { axis, angle }`); the file then writes `kind` only when it is not `Offset`, so files of this stage load unchanged.
4. **One distance per feature,**; the operation takes one per Face, and the feature gets several when a part needs it.
5. **Faces of sheets** are a later stage ([local-face-operations.md](local-face-operations.md#open-points), item 3).

## Links

Linked from [hollow.md](hollow.md) (Decisions), [pattern.md](pattern.md) (sections 8 and 17), [fwpart-compatibility.md](fwpart-compatibility.md) (row 4) and `README.md`.
