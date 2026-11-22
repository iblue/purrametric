# Library

10000 parts, 8789 supported.

| Outcome | Parts |
|---|---|
| Bug | 26 |
| Built | 385 |
| Correct | 6587 |
| FeatureFailed | 405 |
| Invalid | 26 |
| ReferenceFailed | 1209 |
| Timeout | 2 |
| TranslationFailed | 149 |
| Unsupported | 1211 |

Correct among the supported parts: 74.9 %.

## Regressions


0 regressions, 45 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 364 | skText | 00009907 |
| 195 | an imprint edge named by the order of intersections | 00007485 |
| 59 | a region closed by the face of the sketch | 00022157 |
| 53 | imprint of model geometry makeQuery IMPRINT | 00002289 |
| 47 | edge query makeQuery SWEPT_EDGE | 00006068 |
| 39 | skEllipticalArc | 00031269 |
| 28 | fillet crossSection FilletCrossSection.CONIC | 00023477 |
| 26 | an imprint edge named by the order of many intersections | 00001973 |
| 23 | loft point section | 00057555 |
| 20 | a revolve axis of a sketch curve that is no line | 00076999 |
| 20 | cPoint | 00287857 |
| 18 | an imprint edge that bounds no region | 00033645 |
| 18 | transform transformType SCALE_UNIFORMLY | 00055488 |
| 16 | extrude flatOperationType FlatOperationType.REMOVE | 00048799 |
| 14 | loft startCondition | 00044773 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 55 | an edge or a face named so | 00005382 |
| 27 | a face named so | 00007418 |
| 16 | the projection of a face | 00082825 |
| 12 | a region | 00053336 |
| 7 | an entity a sketch has | 00028914 |
| 5 | a body named so | 00007010 |
| 4 | the plane of a sketch | 00262884 |
| 3 | a single plane named so | 00663597 |
| 3 | an entity of a sketch | 00194650 |
| 3 | cap edges that meet in one vertex | 00182030 |
| 3 | no feature F | 00502478 |
| 1 | ')' at | 00903030 |
| 1 | Extrude | 00081238 |
| 1 | a line named so | 00734220 |
| 1 | a sketch with curves | 00291471 |

## FeatureFailed

| Parts | Reason | Example |
|---|---|---|
| 40 | Hollow Operation.Offset.SurfaceEnds | 00003888 |
| 33 | Fillet Operation.Blend.Unclosed | 00009508 |
| 32 | Fillet Operation.Blend.TooBig | 00021824 |
| 22 | Fillet Operation.Blend.NoCap | 00029289 |
| 19 | Chamfer Operation.Blend.Unclosed | 00047613 |
| 17 | Fillet Operation.Blend.NotManifold | 00053161 |
| 13 | Sweep Operation.Sweep.UnsupportedPath | 00154717 |
| 11 | Extrude Operation.Boolean.NotManifold | 00189517 |
| 11 | Fillet Operation.Blend.Unsupported.Support | 00088895 |
| 11 | Hollow Operation.Offset.Collapses | 00004311 |
| 11 | Hollow Operation.Offset.VertexSplits | 00283742 |
| 8 | Chamfer Operation.Blend.NotManifold | 00198133 |
| 8 | Extrude Operation.Boolean.Unresolved | 00036324 |
| 8 | Fillet Operation.Blend.CannotExtend | 00100237 |
| 8 | Revolve Operation.Sweep.CrossesAxis | 00320570 |

## Bug

| Parts | Reason | Example |
|---|---|---|
| 7 | Extrude Internal.Unspecified | 00140449 |
| 4 | Sweep Internal.Unspecified | 00058937 |
| 3 | Fillet Internal.Unspecified | 00161552 |
| 2 | Extrude Internal.Check | 00155660 |
| 2 | Fillet Internal.Check | 00126663 |
| 2 | Loft Internal.Unspecified | 00358109 |
| 1 | Boolean Internal.Unspecified | 00168428 |
| 1 | Chamfer Internal.Check | 00324137 |
| 1 | Extrude Internal.Inconsistent | 00773002 |
| 1 | Hollow Internal.Check | 00474069 |
| 1 | Mirror Internal.Inconsistent | 00034394 |
| 1 | Mirror Internal.Unspecified | 00633159 |

## Invalid

| Parts | Reason | Example |
|---|---|---|
| 24 | Extrude | 00127058 |
| 1 | Revolve | 00184006 |
| 1 | Sweep | 00856629 |

## ReferenceFailed

| Parts | Reason | Example |
|---|---|---|
| 714 | Nurbs( | 00000316 |
| 304 | Unsupported( | 00006870 |
| 182 | Malformed( | 00001048 |
| 4 | Import(EmptyEdge( | 00044002 |
| 2 | Import(VertexOffCurve { edge | 00637444 |
| 2 | panic | 00028825 |
| 1 | invalid | 00846105 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 194 | volume | 00008265 |
| 44 | 2 bodies (2 solids) instead of 1 bodies (1 solids) | 00005667 |
| 26 | area | 00020283 |
| 17 | 1 bodies (1 solids) instead of 2 bodies (2 solids) | 00025350 |
| 16 | 3 bodies (3 solids) instead of 1 bodies (1 solids) | 00005221 |
| 9 | 5 bodies (5 solids) instead of 1 bodies (1 solids) | 00013278 |
| 5 | 2 bodies (2 solids) instead of 3 bodies (3 solids) | 00012830 |
| 5 | 3 bodies (3 solids) instead of 2 bodies (2 solids) | 00096676 |
| 5 | 7 bodies (7 solids) instead of 1 bodies (1 solids) | 00112062 |
| 5 | centroid [- | 00240492 |
| 3 | 1 bodies (1 solids) instead of 3 bodies (3 solids) | 00127481 |
| 3 | 3 bodies (3 solids) instead of 4 bodies (4 solids) | 00054295 |
| 3 | 4 bodies (4 solids) instead of 1 bodies (1 solids) | 00066361 |
| 3 | 4 bodies (4 solids) instead of 2 bodies (2 solids) | 00409501 |
| 3 | 5 bodies (5 solids) instead of 4 bodies (4 solids) | 00253169 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00434536 | 186573 | ReferenceFailed |
| 00061147 | 168783 | ReferenceFailed |
| 00249995 | 95549 | Invalid |
| 00495736 | 91893 | ReferenceFailed |
| 00184006 | 76136 | Invalid |
| 00463446 | 74354 | ReferenceFailed |
| 00320200 | 68755 | FeatureFailed |
| 00569180 | 50588 | ReferenceFailed |
| 00270055 | 48696 | FeatureFailed |
| 00794789 | 48294 | FeatureFailed |
| 00037756 | 45266 | ReferenceFailed |
| 00964366 | 35240 | ReferenceFailed |
| 00013409 | 24647 | ReferenceFailed |
| 00923410 | 24463 | TranslationFailed |
| 00949097 | 24235 | ReferenceFailed |
