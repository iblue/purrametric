# Library

10000 parts, 5271 supported.

| Outcome | Parts |
|---|---|
| Bug | 1 |
| Built | 133 |
| Correct | 4543 |
| FeatureFailed | 65 |
| ReferenceFailed | 479 |
| TranslationFailed | 50 |
| Unsupported | 4729 |

Correct among the supported parts: 86.2 %.

## Regressions


0 regressions, 0 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 582 | chamfer | 00001183 |
| 532 | skFitSpline | 00004129 |
| 397 | hole | 00010527 |
| 282 | shell | 00000316 |
| 273 | skText | 00012224 |
| 256 | face query makeQuery IMPRINT | 00003810 |
| 208 | extrude endBound BoundingType.UP_TO_SURFACE | 00003569 |
| 185 | extrude endBound BoundingType.UP_TO_NEXT | 00001625 |
| 141 | extrude surfaceEntities qUnion | 00002418 |
| 139 | an imprint face that names several regions | 00008265 |
| 137 | loft | 00007767 |
| 136 | imprint of model geometry makeQuery IMPRINT | 00008596 |
| 131 | assignVariable | 00033645 |
| 129 | sweep | 00002526 |
| 119 | an imprint edge named by the order of intersections | 00007485 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 27 | an edge or a face named so | 00047226 |
| 5 | a face named so | 00187844 |
| 4 | a region | 00074927 |
| 3 | the plane of a sketch | 00262884 |
| 2 | an entity a sketch has | 00141366 |
| 2 | no point inside the region Sketch | 00740556 |
| 1 | ')' at | 00903030 |
| 1 | a line named so | 00734220 |
| 1 | a single plane named so | 00715831 |
| 1 | no feature F | 00157960 |
| 1 | no feature FblKMbQ | 00668220 |
| 1 | no feature FcdIcV | 00152712 |
| 1 | no feature FrM | 00212224 |

## FeatureFailed

| Parts | Reason | Example |
|---|---|---|
| 14 | Fillet Operation.Blend.Unclosed | 00039647 |
| 9 | Fillet Operation.Blend.NoCap | 00126663 |
| 8 | Fillet Operation.Blend.TooBig | 00014088 |
| 5 | Fillet Operation.Blend.IntersectionFailed | 00730930 |
| 4 | Fillet Operation.Blend.CannotExtend | 00541491 |
| 3 | Extrude Operation.Boolean.NotManifold | 00189517 |
| 3 | Fillet Operation.Blend.Unsupported.Overflow | 00582579 |
| 3 | Fillet Operation.Blend.Unsupported.Strip | 00097879 |
| 2 | Extrude Check.EdgeTooShort | 00186883 |
| 2 | Fillet Operation.Blend.Breakthrough | 00225097 |
| 2 | Fillet Operation.Blend.NotManifold | 00504825 |
| 2 | Fillet Operation.Blend.Unsupported.Support | 00365325 |
| 1 | Extrude Operation.Sweep.TooShort | 00685670 |
| 1 | Extrude Sketch.BelowMinimumSize | 00964094 |
| 1 | Fillet Operation.Blend.Unsupported.Fold | 00770078 |

## Bug

| Parts | Reason | Example |
|---|---|---|
| 1 | Extrude Internal.Inconsistent | 00583889 |

## ReferenceFailed

| Parts | Reason | Example |
|---|---|---|
| 250 | Unsupported( | 00001406 |
| 217 | Nurbs( | 00000716 |
| 10 | Import(VertexOffCurve { edge | 00085200 |
| 2 | Import(OutOfTolerance { cell | 00367231 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 84 | volume | 00004952 |
| 12 | area | 00032969 |
| 9 | 2 bodies (2 solids) instead of 1 solids | 00005667 |
| 4 | 1 bodies (1 solids) instead of 2 solids | 00042098 |
| 3 | 3 bodies (3 solids) instead of 1 solids | 00057438 |
| 2 | 2 bodies (2 solids) instead of 3 solids | 00012830 |
| 2 | 5 bodies (5 solids) instead of 1 solids | 00013278 |
| 2 | 6 bodies (6 solids) instead of 1 solids | 00196760 |
| 1 | 1 bodies (1 solids) instead of 3 solids | 00356208 |
| 1 | 10 bodies (10 solids) instead of 7 solids | 00010595 |
| 1 | 12 bodies (12 solids) instead of 6 solids | 00982868 |
| 1 | 2 bodies (2 solids) instead of 4 solids | 00682855 |
| 1 | 2 bodies (2 solids) instead of 6 solids | 00698907 |
| 1 | 3 bodies (3 solids) instead of 4 solids | 00870141 |
| 1 | 38 bodies (38 solids) instead of 39 solids | 00139416 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00013409 | 17994 | Unsupported |
| 00518456 | 13599 | Correct |
| 00126663 | 9458 | FeatureFailed |
| 00546993 | 8236 | Correct |
| 00600312 | 6580 | Correct |
| 00229646 | 6137 | Unsupported |
| 00124464 | 5830 | ReferenceFailed |
| 00751904 | 5192 | Unsupported |
| 00898553 | 2543 | Correct |
| 00297916 | 2118 | Unsupported |
| 00100012 | 1988 | Unsupported |
| 00730930 | 1968 | FeatureFailed |
| 00839344 | 1938 | Unsupported |
| 00175349 | 1927 | Unsupported |
| 00010215 | 1751 | Correct |
