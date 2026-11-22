# Library

10000 parts, 8783 supported.

| Outcome | Parts |
|---|---|
| Bug | 21 |
| Built | 379 |
| Correct | 6542 |
| FeatureFailed | 488 |
| Invalid | 25 |
| ReferenceFailed | 1182 |
| Timeout | 4 |
| TranslationFailed | 142 |
| Unsupported | 1217 |

Correct among the supported parts: 74.5 %.

## Regressions


0 regressions, 290 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 363 | skText | 00009907 |
| 195 | an imprint edge named by the order of intersections | 00007485 |
| 57 | a region closed by the face of the sketch | 00022157 |
| 51 | imprint of model geometry makeQuery IMPRINT | 00002289 |
| 47 | edge query makeQuery SWEPT_EDGE | 00006068 |
| 39 | skEllipticalArc | 00031269 |
| 28 | fillet crossSection FilletCrossSection.CONIC | 00023477 |
| 28 | loft face section | 00016167 |
| 26 | an imprint edge named by the order of many intersections | 00001973 |
| 20 | a revolve axis of a sketch curve that is no line | 00076999 |
| 19 | loft point section | 00057555 |
| 18 | an imprint edge that bounds no region | 00033645 |
| 18 | cPoint | 00287857 |
| 18 | transform transformType SCALE_UNIFORMLY | 00055488 |
| 16 | extrude flatOperationType FlatOperationType.REMOVE | 00048799 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 54 | an edge or a face named so | 00005382 |
| 27 | a face named so | 00007418 |
| 14 | the projection of a face | 00082825 |
| 12 | a region | 00053336 |
| 7 | an entity a sketch has | 00028914 |
| 5 | a body named so | 00007010 |
| 4 | the plane of a sketch | 00262884 |
| 3 | a single plane named so | 00663597 |
| 3 | cap edges that meet in one vertex | 00182030 |
| 2 | no feature F | 00502478 |
| 1 | ')' at | 00903030 |
| 1 | Extrude | 00081238 |
| 1 | a line named so | 00734220 |
| 1 | a sketch with curves | 00291471 |
| 1 | an entity of a sketch | 00542115 |

## FeatureFailed

| Parts | Reason | Example |
|---|---|---|
| 37 | Hollow Operation.Offset.SurfaceEnds | 00003888 |
| 33 | Sweep Operation.Sweep.PathCorner | 00002526 |
| 30 | Fillet Operation.Blend.TooBig | 00021824 |
| 30 | Fillet Operation.Blend.Unclosed | 00009508 |
| 22 | Fillet Operation.Blend.NoCap | 00029289 |
| 19 | Chamfer Operation.Blend.Unclosed | 00047613 |
| 18 | Hollow Operation.Offset.LoopsPass | 00190233 |
| 17 | Fillet Operation.Blend.NotManifold | 00053161 |
| 16 | Hollow Operation.Offset.VertexSplits | 00203295 |
| 15 | Hollow Operation.Offset.EdgeLost | 00095773 |
| 14 | Sweep Operation.Sweep.NotNormalToPath | 00058937 |
| 13 | Sweep Operation.Sweep.UnsupportedPath | 00154717 |
| 11 | Extrude Operation.Boolean.NotManifold | 00189517 |
| 11 | Fillet Operation.Blend.Unsupported.Support | 00088895 |
| 11 | Sweep Operation.Sweep.AxisNotInPlane | 00030209 |

## Bug

| Parts | Reason | Example |
|---|---|---|
| 5 | Extrude Internal.Unspecified | 00140449 |
| 3 | Fillet Internal.Unspecified | 00161552 |
| 2 | Extrude Internal.Check | 00155660 |
| 2 | Fillet Internal.Check | 00126663 |
| 2 | Sweep Internal.Unspecified | 00082454 |
| 1 | Boolean Internal.Unspecified | 00168428 |
| 1 | Chamfer Internal.Check | 00324137 |
| 1 | Extrude Internal.Inconsistent | 00773002 |
| 1 | Hollow Internal.Check | 00474069 |
| 1 | Loft Internal.Unspecified | 00358109 |
| 1 | Mirror Internal.Inconsistent | 00034394 |
| 1 | Mirror Internal.Unspecified | 00633159 |

## Invalid

| Parts | Reason | Example |
|---|---|---|
| 24 | Extrude | 00127058 |
| 1 | Sweep | 00856629 |

## ReferenceFailed

| Parts | Reason | Example |
|---|---|---|
| 536 | Unsupported( | 00000316 |
| 459 | Nurbs( | 00000716 |
| 180 | Malformed( | 00001048 |
| 2 | Import(EmptyEdge( | 00044002 |
| 2 | Import(VertexOffCurve { edge | 00637444 |
| 2 | panic | 00028825 |
| 1 | invalid | 00846105 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 192 | volume | 00008265 |
| 43 | 2 bodies (2 solids) instead of 1 bodies (1 solids) | 00005667 |
| 25 | area | 00020283 |
| 17 | 1 bodies (1 solids) instead of 2 bodies (2 solids) | 00025350 |
| 16 | 3 bodies (3 solids) instead of 1 bodies (1 solids) | 00005221 |
| 9 | 5 bodies (5 solids) instead of 1 bodies (1 solids) | 00013278 |
| 5 | 2 bodies (2 solids) instead of 3 bodies (3 solids) | 00012830 |
| 5 | 7 bodies (7 solids) instead of 1 bodies (1 solids) | 00112062 |
| 5 | centroid [- | 00240492 |
| 4 | 3 bodies (3 solids) instead of 2 bodies (2 solids) | 00096676 |
| 3 | 1 bodies (1 solids) instead of 3 bodies (3 solids) | 00127481 |
| 3 | 3 bodies (3 solids) instead of 4 bodies (4 solids) | 00054295 |
| 3 | 4 bodies (4 solids) instead of 1 bodies (1 solids) | 00066361 |
| 3 | 4 bodies (4 solids) instead of 2 bodies (2 solids) | 00409501 |
| 3 | 5 bodies (5 solids) instead of 4 bodies (4 solids) | 00253169 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00434536 | 212311 | ReferenceFailed |
| 00463446 | 134394 | ReferenceFailed |
| 00495736 | 132798 | ReferenceFailed |
| 00037756 | 96867 | ReferenceFailed |
| 00320200 | 83469 | FeatureFailed |
| 00249995 | 77681 | Invalid |
| 00846589 | 51300 | TranslationFailed |
| 00270055 | 43197 | FeatureFailed |
| 00569180 | 37657 | ReferenceFailed |
| 00882857 | 35930 | Unsupported |
| 00088636 | 33053 | TranslationFailed |
| 00390656 | 26201 | ReferenceFailed |
| 00072969 | 25003 | ReferenceFailed |
| 00964366 | 22370 | ReferenceFailed |
| 00031474 | 21853 | Unsupported |
