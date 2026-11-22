# Library

10000 parts, 9362 supported.

| Outcome | Parts |
|---|---|
| Bug | 17 |
| Built | 542 |
| Correct | 7305 |
| FeatureFailed | 454 |
| Invalid | 38 |
| ReferenceFailed | 831 |
| Timeout | 6 |
| TranslationFailed | 169 |
| Unsupported | 638 |

Correct among the supported parts: 78.0 %.

## Regressions

- 00188847: Timeout

1 regressions, 49 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 198 | an imprint edge named by the order of intersections | 00007485 |
| 50 | edge query makeQuery SWEPT_EDGE | 00006068 |
| 35 | imprint of model geometry makeQuery IMPRINT | 00002289 |
| 26 | an imprint edge named by the order of many intersections | 00001973 |
| 25 | a region closed by the face of the sketch | 00033431 |
| 24 | loft point section | 00057555 |
| 21 | cPoint | 00287857 |
| 21 | transform transformType SCALE_UNIFORMLY | 00055488 |
| 18 | loft startCondition | 00044773 |
| 13 | circularPattern patternType PatternType.FACE | 00112703 |
| 11 | edge query makeQuery MID_CAP_EDGE | 00014088 |
| 11 | sweep path makeQuery CAP_EDGE | 00045665 |
| 10 | edge query of a hole makeQuery SWEPT_EDGE | 00063535 |
| 9 | edges a true dependency tells apart | 00014685 |
| 9 | plane entity qBodyType | 00090913 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 66 | an edge or a face named so | 00005382 |
| 23 | a face named so | 00007418 |
| 18 | a region | 00061253 |
| 17 | the projection of a face | 00082825 |
| 7 | a body named so | 00007010 |
| 7 | an entity a sketch has | 00028914 |
| 5 | the plane of a sketch | 00262884 |
| 4 | a single plane named so | 00278919 |
| 3 | an entity of a sketch | 00194650 |
| 3 | cap edges that meet in one vertex | 00182030 |
| 3 | no feature F | 00502478 |
| 2 | an original set | 00525224 |
| 1 | ')' at | 00903030 |
| 1 | Extrude | 00081238 |
| 1 | a line named so | 00734220 |

## FeatureFailed

| Parts | Reason | Example |
|---|---|---|
| 41 | Hollow Operation.Offset.SurfaceEnds | 00003888 |
| 39 | Fillet Operation.Blend.Unclosed | 00009508 |
| 32 | Fillet Operation.Blend.TooBig | 00021824 |
| 19 | Fillet Operation.Blend.NotManifold | 00053161 |
| 18 | Chamfer Operation.Blend.Unclosed | 00047613 |
| 15 | Fillet Operation.Blend.NoCap | 00066274 |
| 13 | Sweep Operation.Sweep.UnsupportedPath | 00154717 |
| 12 | Hollow Operation.Offset.VertexSplits | 00283742 |
| 12 | Sketch Sketch.Degenerate | 00034623 |
| 11 | Extrude Operation.Boolean.Unresolved | 00036324 |
| 11 | Fillet Operation.Blend.Unsupported.RunOut | 00088684 |
| 11 | Fillet Operation.Blend.Unsupported.Support | 00088895 |
| 11 | Hollow Operation.Offset.Collapses | 00004311 |
| 10 | Chamfer Operation.Blend.NotManifold | 00198133 |
| 10 | Extrude Operation.Boolean.NotManifold | 00189517 |

## Bug

| Parts | Reason | Example |
|---|---|---|
| 3 | Extrude Internal.Inconsistent | 00322837 |
| 3 | Fillet Internal.Unspecified | 00161552 |
| 2 | Extrude Internal.Check | 00155660 |
| 2 | Extrude Internal.Unspecified | 00147095 |
| 2 | Fillet Internal.Check | 00126663 |
| 1 | Chamfer Internal.Check | 00324137 |
| 1 | Hollow Internal.Check | 00474069 |
| 1 | Loft Internal.Unspecified | 00358109 |
| 1 | Mirror Internal.Inconsistent | 00034394 |
| 1 | Sweep Internal.Inconsistent | 00188075 |

## Invalid

| Parts | Reason | Example |
|---|---|---|
| 33 | Extrude | 00127058 |
| 3 | Revolve | 00184006 |
| 1 | Loft | 00776983 |
| 1 | Sweep | 00856629 |

## ReferenceFailed

| Parts | Reason | Example |
|---|---|---|
| 668 | Unsupported( | 00004129 |
| 123 | Malformed( | 00001048 |
| 15 | Nurbs( | 00029912 |
| 10 | Import(EmptyEdge( | 00044002 |
| 7 | invalid | 00098980 |
| 4 | panic | 00028825 |
| 3 | Import(VertexOffCurve { edge | 00637444 |
| 1 | Import | 00297350 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 280 | volume | 00008265 |
| 52 | 2 bodies (2 solids) instead of 1 bodies (1 solids) | 00005667 |
| 34 | area | 00020283 |
| 26 | 3 bodies (3 solids) instead of 1 bodies (1 solids) | 00005221 |
| 20 | 1 bodies (1 solids) instead of 2 bodies (2 solids) | 00025350 |
| 10 | 5 bodies (5 solids) instead of 1 bodies (1 solids) | 00013278 |
| 8 | 3 bodies (3 solids) instead of 2 bodies (2 solids) | 00012986 |
| 5 | 1 bodies (1 solids) instead of 3 bodies (3 solids) | 00127481 |
| 5 | 2 bodies (2 solids) instead of 3 bodies (3 solids) | 00012830 |
| 5 | 5 bodies (5 solids) instead of 6 bodies (6 solids) | 00284332 |
| 5 | 6 bodies (6 solids) instead of 1 bodies (1 solids) | 00117399 |
| 5 | 7 bodies (7 solids) instead of 1 bodies (1 solids) | 00112062 |
| 4 | 2 bodies (2 solids) instead of 4 bodies (4 solids) | 00637036 |
| 4 | 4 bodies (4 solids) instead of 1 bodies (1 solids) | 00173693 |
| 4 | 4 bodies (4 solids) instead of 5 bodies (5 solids) | 00307354 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00061147 | 148919 | ReferenceFailed |
| 00665440 | 100172 | ReferenceFailed |
| 00719303 | 98776 | TranslationFailed |
| 00495736 | 91766 | ReferenceFailed |
| 00184006 | 85625 | Invalid |
| 00463446 | 76489 | ReferenceFailed |
| 00320200 | 73386 | FeatureFailed |
| 00402952 | 71131 | FeatureFailed |
| 00633645 | 68897 | Built |
| 00249995 | 57728 | Invalid |
| 00826014 | 56802 | ReferenceFailed |
| 00569180 | 53210 | Correct |
| 00431181 | 45791 | Correct |
| 00644122 | 45694 | Built |
| 00037756 | 45190 | ReferenceFailed |
