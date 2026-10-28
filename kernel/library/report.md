# Library

10000 parts, 4581 supported.

| Outcome | Parts |
|---|---|
| Bug | 396 |
| Built | 197 |
| Correct | 2786 |
| Crash | 2 |
| FeatureFailed | 147 |
| ReferenceFailed | 41 |
| Timeout | 1 |
| TranslationFailed | 1011 |
| Unsupported | 5419 |

Correct among the supported parts: 60.8 %.

## Regressions


0 regressions, 0 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 877 | revolve | 00000161 |
| 860 | fillet | 00001183 |
| 495 | skFitSpline | 00004129 |
| 424 | extrude endBound BoundingType.THROUGH_ALL | 00001406 |
| 385 | cPlane | 00002526 |
| 305 | chamfer | 00002882 |
| 258 | hole | 00010527 |
| 200 | skText | 00012224 |
| 186 | shell | 00000316 |
| 161 | face query makeQuery IMPRINT | 00003810 |
| 149 | a region closed by the face of the sketch | 00022317 |
| 131 | assignVariable | 00033645 |
| 100 | extrude endBound BoundingType.UP_TO_SURFACE | 00003569 |
| 94 | extrude surfaceEntities qUnion | 00002418 |
| 93 | sweep | 00017669 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 346 | a single region bounded so | 00001973 |
| 251 | a region bounded so | 00008331 |
| 146 | a face named so | 00010429 |
| 51 | no entity | 00007485 |
| 49 | the depth of an extrude | 00003368 |
| 32 | no entity E | 00002289 |
| 19 | no feature F | 00066361 |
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
| 42 | Extrude Operation.Boolean.IntersectionFailed.NotConverged | 00004035 |
| 40 | Sketch Sketch.Degenerate | 00032969 |
| 19 | Extrude Parameter.NoContact | 00009641 |
| 19 | Extrude Parameter.RegionsFromDifferentSketches | 00049203 |
| 11 | Extrude Parameter.NothingRemoved | 00061253 |
| 4 | Extrude Operation.Boolean.IntersectionFailed.Unsupported | 00489584 |
| 3 | Sketch Sketch.IntersectionFailed | 00217745 |
| 2 | Extrude Operation.Boolean.BelowMinimumSize | 00063226 |
| 2 | Extrude Parameter.LengthNotPositive | 00711819 |
| 2 | Extrude Sketch.BelowMinimumSize | 00193344 |
| 1 | Extrude Operation.Boolean.IntersectionFailed.Coincident | 00483823 |
| 1 | Extrude Operation.Boolean.NotManifold | 00815979 |
| 1 | Extrude Sketch.IntersectionFailed | 00008413 |

## Bug

| Parts | Reason | Example |
|---|---|---|
| 380 | Extrude Internal.Inconsistent | 00002598 |
| 15 | Extrude Internal.Unspecified | 00014199 |
| 1 | Extrude Internal.Check | 00761606 |

## ReferenceFailed

| Parts | Reason | Example |
|---|---|---|
| 24 | Import(OutOfTolerance { cell | 00053418 |
| 16 | Unsupported( | 00040871 |
| 1 | Import(Fit { face | 00808910 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 59 | volume | 00010215 |
| 39 | 1 bodies (1 solids) instead of 2 solids | 00071405 |
| 13 | 1 bodies (1 solids) instead of 3 solids | 00163439 |
| 13 | 1 bodies (1 solids) instead of 4 solids | 00028996 |
| 9 | 1 bodies (1 solids) instead of 14 solids | 00014879 |
| 8 | 1 bodies (1 solids) instead of 6 solids | 00230488 |
| 7 | area | 00227855 |
| 6 | 1 bodies (1 solids) instead of 15 solids | 00089424 |
| 5 | 1 bodies (1 solids) instead of 12 solids | 00174245 |
| 5 | 1 bodies (1 solids) instead of 13 solids | 00279005 |
| 3 | 1 bodies (1 solids) instead of 10 solids | 00291771 |
| 3 | 1 bodies (1 solids) instead of 18 solids | 00089996 |
| 2 | 1 bodies (1 solids) instead of 11 solids | 00558611 |
| 2 | 1 bodies (1 solids) instead of 17 solids | 00435172 |
| 2 | 1 bodies (1 solids) instead of 19 solids | 00500360 |

## Crash

| Parts | Reason | Example |
|---|---|---|
| 2 | panic | 00361187 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00839344 | 196111 | TranslationFailed |
| 00925893 | 112483 | Correct |
| 00546993 | 22430 | Correct |
| 00324876 | 17974 | Correct |
| 00183269 | 16153 | Unsupported |
| 00331860 | 13532 | Correct |
| 00959938 | 4077 | Unsupported |
| 00018584 | 3885 | Bug |
| 00272177 | 2182 | ReferenceFailed |
| 00010215 | 2019 | Built |
| 00320200 | 1735 | Unsupported |
| 00126918 | 1553 | Built |
| 00705027 | 1389 | Unsupported |
| 00502828 | 910 | Built |
| 00568956 | 749 | TranslationFailed |
