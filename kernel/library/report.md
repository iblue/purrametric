# Library

10000 parts, 4309 supported.

| Outcome | Parts |
|---|---|
| Bug | 1 |
| Built | 82 |
| Correct | 3090 |
| FeatureFailed | 15 |
| ReferenceFailed | 48 |
| Timeout | 1 |
| TranslationFailed | 1072 |
| Unsupported | 5691 |

Correct among the supported parts: 71.7 %.

## Regressions


0 regressions, 304 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 941 | fillet | 00001183 |
| 886 | revolve | 00000161 |
| 496 | skFitSpline | 00004129 |
| 440 | extrude endBound BoundingType.THROUGH_ALL | 00001406 |
| 402 | cPlane | 00002526 |
| 334 | chamfer | 00002882 |
| 265 | hole | 00010527 |
| 208 | skText | 00012224 |
| 190 | shell | 00000316 |
| 171 | face query makeQuery IMPRINT | 00003810 |
| 153 | a region closed by the face of the sketch | 00022157 |
| 131 | assignVariable | 00033645 |
| 119 | extrude endBound BoundingType.UP_TO_NEXT | 00001625 |
| 109 | extrude endBound BoundingType.UP_TO_SURFACE | 00003569 |
| 99 | extrude surfaceEntities qUnion | 00002418 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 359 | a single region bounded so | 00001973 |
| 259 | a region bounded so | 00008331 |
| 178 | a face named so | 00010429 |
| 52 | no entity | 00007485 |
| 50 | the depth of an extrude | 00003368 |
| 36 | no entity E | 00002289 |
| 20 | no feature F | 00066361 |
| 6 | no entity f | 00035758 |
| 4 | no entity c | 00308004 |
| 4 | no entity e | 00015636 |
| 2 | the depth of the second direction | 00351731 |
| 2 | the plane of a sketch | 00985586 |
| 1 | ')' at | 00903030 |
| 1 | no entity Av | 00705852 |
| 1 | no entity BsrFIKC | 00845207 |

## FeatureFailed

| Parts | Reason | Example |
|---|---|---|
| 4 | Sketch Sketch.IntersectionFailed | 00217745 |
| 3 | Extrude Operation.Boolean.IntersectionFailed.Unsupported | 00489584 |
| 2 | Extrude Operation.Boolean.BelowMinimumSize | 00063226 |
| 2 | Extrude Operation.Boolean.IntersectionFailed.NotConverged | 00224247 |
| 2 | Extrude Sketch.BelowMinimumSize | 00193344 |
| 1 | Extrude Operation.Boolean.NotManifold | 00815979 |
| 1 | Extrude Sketch.IntersectionFailed | 00008413 |

## Bug

| Parts | Reason | Example |
|---|---|---|
| 1 | Extrude Internal.Inconsistent | 00483823 |

## ReferenceFailed

| Parts | Reason | Example |
|---|---|---|
| 28 | Import(OutOfTolerance { cell | 00053418 |
| 16 | Unsupported( | 00040871 |
| 3 | Import(VertexOffCurve { edge | 00183422 |
| 1 | Import(Fit { face | 00808910 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 46 | volume | 00024747 |
| 8 | 1 bodies (1 solids) instead of 2 solids | 00005667 |
| 7 | area | 00227855 |
| 4 | 2 bodies (2 solids) instead of 3 solids | 00182614 |
| 3 | 2 bodies (2 solids) instead of 1 solids | 00163310 |
| 2 | 1 bodies (1 solids) instead of 3 solids | 00486686 |
| 1 | 1 bodies (1 solids) instead of 4 solids | 00481651 |
| 1 | 1 bodies (1 solids) instead of 6 solids | 00643483 |
| 1 | 1 bodies (1 solids) instead of 8 solids | 00835802 |
| 1 | 2 bodies (2 solids) instead of 5 solids | 00294176 |
| 1 | 3 bodies (3 solids) instead of 1 solids | 00837069 |
| 1 | 3 bodies (3 solids) instead of 2 solids | 00142651 |
| 1 | 3 bodies (3 solids) instead of 9 solids | 00496136 |
| 1 | 35 bodies (35 solids) instead of 125 solids | 00126918 |
| 1 | 4 bodies (4 solids) instead of 1 solids | 00485214 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00839344 | 295095 | TranslationFailed |
| 00925893 | 210055 | Correct |
| 00546993 | 51142 | Correct |
| 00324876 | 44427 | Correct |
| 00183269 | 39457 | Unsupported |
| 00331860 | 31470 | Correct |
| 00018584 | 12066 | Unsupported |
| 00959938 | 7525 | Unsupported |
| 00010215 | 5916 | Correct |
| 00126918 | 4295 | Built |
| 00272177 | 4222 | ReferenceFailed |
| 00320200 | 3579 | Unsupported |
| 00705027 | 3284 | Unsupported |
| 00568956 | 2956 | TranslationFailed |
| 00271714 | 2768 | Correct |
