# Library

10000 parts, 4937 supported.

| Outcome | Parts |
|---|---|
| Bug | 6 |
| Built | 99 |
| Correct | 3371 |
| FeatureFailed | 288 |
| Invalid | 1 |
| ReferenceFailed | 65 |
| TranslationFailed | 1107 |
| Unsupported | 5063 |

Correct among the supported parts: 68.3 %.

## Regressions


0 regressions, 281 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 891 | revolve | 00000161 |
| 500 | skFitSpline | 00004129 |
| 487 | extrude endBound BoundingType.THROUGH_ALL | 00001406 |
| 415 | cPlane | 00002526 |
| 378 | chamfer | 00001183 |
| 292 | hole | 00010527 |
| 224 | skText | 00012224 |
| 216 | shell | 00000316 |
| 182 | face query makeQuery IMPRINT | 00003810 |
| 157 | a region closed by the face of the sketch | 00022157 |
| 131 | assignVariable | 00033645 |
| 128 | extrude endBound BoundingType.UP_TO_NEXT | 00001625 |
| 120 | extrude endBound BoundingType.UP_TO_SURFACE | 00003569 |
| 104 | extrude surfaceEntities qUnion | 00002418 |
| 94 | sweep | 00017669 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 364 | a single region bounded so | 00001973 |
| 271 | a region bounded so | 00008331 |
| 138 | an edge or a face named so | 00004952 |
| 83 | a face named so | 00013409 |
| 58 | no entity | 00006068 |
| 42 | no entity E | 00002289 |
| 20 | no feature F | 00066361 |
| 7 | no entity f | 00035758 |
| 4 | no entity c | 00308004 |
| 4 | no entity e | 00015636 |
| 2 | no entity a | 00554380 |
| 2 | the plane of a sketch | 00985586 |
| 1 | ')' at | 00903030 |
| 1 | no entity Av | 00705852 |
| 1 | no entity BiHuEt | 00273756 |

## FeatureFailed

| Parts | Reason | Example |
|---|---|---|
| 95 | Fillet Operation.Blend.Unsupported.Strip | 00002062 |
| 44 | Fillet Operation.Blend.Unsupported.Overflow | 00005580 |
| 39 | Fillet Operation.Blend.Unsupported.Vertex | 00051416 |
| 35 | Fillet Operation.Blend.NoCap | 00037412 |
| 26 | Fillet Operation.Blend.Unsupported.Surface | 00009641 |
| 19 | Fillet Operation.Blend.IntersectionFailed | 00032662 |
| 17 | Fillet Operation.Blend.TooBig | 00010429 |
| 3 | Extrude Operation.Boolean.IntersectionFailed.Unsupported | 00489584 |
| 2 | Extrude Operation.Boolean.BelowMinimumSize | 00063226 |
| 2 | Extrude Operation.Boolean.IntersectionFailed.NotConverged | 00224247 |
| 2 | Extrude Sketch.BelowMinimumSize | 00193344 |
| 1 | Extrude Operation.Boolean.NotManifold | 00815979 |
| 1 | Extrude Operation.Sweep.TooShort | 00685670 |
| 1 | Extrude Sketch.IntersectionFailed | 00008413 |
| 1 | Fillet Operation.Blend.SmoothEdge | 00691410 |

## Bug

| Parts | Reason | Example |
|---|---|---|
| 4 | Extrude Internal.Inconsistent | 00254672 |
| 1 | Fillet Internal.InvalidId | 00328925 |
| 1 | Fillet Internal.Unspecified | 00690153 |

## Invalid

| Parts | Reason | Example |
|---|---|---|
| 1 | Extrude | 00722734 |

## ReferenceFailed

| Parts | Reason | Example |
|---|---|---|
| 39 | Import(OutOfTolerance { cell | 00053418 |
| 16 | Unsupported( | 00040871 |
| 5 | panic | 00297664 |
| 4 | Import(VertexOffCurve { edge | 00183422 |
| 1 | Import(Fit { face | 00808910 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 53 | volume | 00024747 |
| 10 | 1 bodies (1 solids) instead of 2 solids | 00005667 |
| 9 | area | 00227855 |
| 4 | 2 bodies (2 solids) instead of 3 solids | 00182614 |
| 3 | 2 bodies (2 solids) instead of 1 solids | 00163310 |
| 2 | 1 bodies (1 solids) instead of 3 solids | 00486686 |
| 2 | 1 bodies (1 solids) instead of 4 solids | 00138215 |
| 2 | 1 bodies (1 solids) instead of 6 solids | 00364778 |
| 1 | 1 bodies (1 solids) instead of 21 solids | 00939902 |
| 1 | 1 bodies (1 solids) instead of 8 solids | 00835802 |
| 1 | 2 bodies (2 solids) instead of 5 solids | 00294176 |
| 1 | 3 bodies (3 solids) instead of 1 solids | 00837069 |
| 1 | 3 bodies (3 solids) instead of 2 solids | 00142651 |
| 1 | 3 bodies (3 solids) instead of 4 solids | 00192072 |
| 1 | 3 bodies (3 solids) instead of 5 solids | 00445443 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00546993 | 6680 | Correct |
| 00272177 | 1980 | ReferenceFailed |
| 00654385 | 1925 | Correct |
| 00722734 | 1731 | Invalid |
| 00229646 | 1340 | Unsupported |
| 00331860 | 1259 | Correct |
| 00925893 | 1011 | Correct |
| 00705168 | 891 | Correct |
| 00010215 | 798 | Correct |
| 00378465 | 673 | Correct |
| 00705027 | 662 | Unsupported |
| 00839344 | 642 | TranslationFailed |
| 00502828 | 605 | Correct |
| 00649071 | 560 | Correct |
| 00956207 | 537 | Correct |
