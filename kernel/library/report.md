# Library

10000 parts, 8765 supported.

| Outcome | Parts |
|---|---|
| Bug | 21 |
| Built | 294 |
| Correct | 7693 |
| FeatureFailed | 491 |
| Invalid | 26 |
| ReferenceFailed | 92 |
| Timeout | 2 |
| TranslationFailed | 146 |
| Unsupported | 1235 |

Correct among the supported parts: 87.8 %.

## Regressions


0 regressions, 675 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 363 | skText | 00009907 |
| 195 | an imprint edge named by the order of intersections | 00007485 |
| 78 | a region closed by the face of the sketch | 00007010 |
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
| 17 | transform transformType SCALE_UNIFORMLY | 00055488 |
| 16 | extrude flatOperationType FlatOperationType.REMOVE | 00048799 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 56 | an edge or a face named so | 00005382 |
| 29 | a face named so | 00007418 |
| 14 | the projection of a face | 00082825 |
| 12 | a region | 00053336 |
| 7 | an entity a sketch has | 00028914 |
| 4 | a body named so | 00052750 |
| 4 | the plane of a sketch | 00262884 |
| 3 | a single plane named so | 00663597 |
| 3 | cap edges that meet in one vertex | 00182030 |
| 2 | a line named so | 00035758 |
| 2 | no feature F | 00502478 |
| 1 | ')' at | 00903030 |
| 1 | Extrude | 00081238 |
| 1 | a sketch with curves | 00291471 |
| 1 | an entity of a sketch | 00542115 |

## FeatureFailed

| Parts | Reason | Example |
|---|---|---|
| 37 | Hollow Operation.Offset.SurfaceEnds | 00003888 |
| 33 | Sweep Operation.Sweep.PathCorner | 00002526 |
| 30 | Fillet Operation.Blend.TooBig | 00021824 |
| 30 | Fillet Operation.Blend.Unclosed | 00009508 |
| 23 | Fillet Operation.Blend.NoCap | 00029289 |
| 19 | Hollow Operation.Offset.LoopsPass | 00190233 |
| 18 | Chamfer Operation.Blend.Unclosed | 00047613 |
| 17 | Fillet Operation.Blend.NotManifold | 00053161 |
| 16 | Hollow Operation.Offset.EdgeLost | 00095773 |
| 16 | Hollow Operation.Offset.VertexSplits | 00203295 |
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
| 1 | Revolve | 00184006 |
| 1 | Sweep | 00856629 |

## ReferenceFailed

| Parts | Reason | Example |
|---|---|---|
| 26 | Nurbs( | 00029066 |
| 19 | Unsupported( | 00004391 |
| 12 | Import | 00157862 |
| 12 | Import(Fit { face | 00084179 |
| 8 | panic | 00004129 |
| 4 | Import(OutOfTolerance { cell | 00673725 |
| 4 | Import(VertexOffCurve { edge | 00330491 |
| 3 | Import(Unbounded( | 00316657 |
| 1 | Import(EmptyEdge( | 00281660 |
| 1 | Import(Seam( | 00723529 |
| 1 | a sliver of volume | 00008413 |
| 1 | invalid | 00734643 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 137 | volume | 00008265 |
| 30 | 2 bodies (2 solids) instead of 1 bodies (1 solids) | 00042600 |
| 28 | 1 bodies (1 solids) instead of 2 bodies (2 solids) | 00067951 |
| 12 | area | 00165475 |
| 7 | 2 bodies (2 solids) instead of 3 bodies (3 solids) | 00012986 |
| 7 | 3 bodies (3 solids) instead of 2 bodies (2 solids) | 00023309 |
| 6 | 1 bodies (1 solids) instead of 3 bodies (3 solids) | 00076476 |
| 5 | 5 bodies (5 solids) instead of 4 bodies (4 solids) | 00044002 |
| 3 | 1 bodies (1 solids) instead of 4 bodies (4 solids) | 00405817 |
| 3 | 1 bodies (1 solids) instead of 6 bodies (6 solids) | 00364778 |
| 3 | 3 bodies (3 solids) instead of 1 bodies (1 solids) | 00005221 |
| 2 | 1 bodies (1 solids) instead of 9 bodies (9 solids) | 00319081 |
| 2 | 3 bodies (3 solids) instead of 9 bodies (9 solids) | 00496136 |
| 2 | 5 bodies (5 solids) instead of 6 bodies (6 solids) | 00371412 |
| 2 | 7 bodies (7 solids) instead of 6 bodies (6 solids) | 00178263 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00434536 | 213133 | ReferenceFailed |
| 00463446 | 137352 | Correct |
| 00495736 | 104388 | Correct |
| 00184006 | 91577 | Invalid |
| 00320200 | 79345 | FeatureFailed |
| 00569180 | 75488 | Correct |
| 00794789 | 68212 | FeatureFailed |
| 00249995 | 60565 | Invalid |
| 00037756 | 58552 | ReferenceFailed |
| 00964366 | 48962 | ReferenceFailed |
| 00390656 | 33289 | Built |
| 00270055 | 29345 | FeatureFailed |
| 00949097 | 28446 | Correct |
| 00846589 | 25582 | TranslationFailed |
| 00031474 | 23697 | Unsupported |
