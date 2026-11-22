# Library

10000 parts, 8771 supported.

| Outcome | Parts |
|---|---|
| Bug | 26 |
| Built | 299 |
| Correct | 7756 |
| FeatureFailed | 405 |
| Invalid | 26 |
| ReferenceFailed | 100 |
| Timeout | 5 |
| TranslationFailed | 154 |
| Unsupported | 1229 |

Correct among the supported parts: 88.4 %.

## Regressions


0 regressions, 63 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 364 | skText | 00009907 |
| 195 | an imprint edge named by the order of intersections | 00007485 |
| 80 | a region closed by the face of the sketch | 00007010 |
| 53 | imprint of model geometry makeQuery IMPRINT | 00002289 |
| 47 | edge query makeQuery SWEPT_EDGE | 00006068 |
| 39 | skEllipticalArc | 00031269 |
| 28 | fillet crossSection FilletCrossSection.CONIC | 00023477 |
| 26 | an imprint edge named by the order of many intersections | 00001973 |
| 23 | loft point section | 00057555 |
| 20 | a revolve axis of a sketch curve that is no line | 00076999 |
| 20 | cPoint | 00287857 |
| 18 | an imprint edge that bounds no region | 00033645 |
| 17 | transform transformType SCALE_UNIFORMLY | 00055488 |
| 16 | extrude flatOperationType FlatOperationType.REMOVE | 00048799 |
| 14 | edge query makeQuery TWEAK_EDGE | 00081503 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 58 | an edge or a face named so | 00005382 |
| 29 | a face named so | 00007418 |
| 16 | the projection of a face | 00082825 |
| 12 | a region | 00053336 |
| 7 | an entity a sketch has | 00028914 |
| 4 | a body named so | 00052750 |
| 4 | the plane of a sketch | 00262884 |
| 3 | a single plane named so | 00663597 |
| 3 | an entity of a sketch | 00194650 |
| 3 | cap edges that meet in one vertex | 00182030 |
| 3 | no feature F | 00502478 |
| 2 | a line named so | 00035758 |
| 1 | ')' at | 00903030 |
| 1 | Extrude | 00081238 |
| 1 | a sketch with curves | 00291471 |

## FeatureFailed

| Parts | Reason | Example |
|---|---|---|
| 40 | Hollow Operation.Offset.SurfaceEnds | 00003888 |
| 33 | Fillet Operation.Blend.Unclosed | 00009508 |
| 32 | Fillet Operation.Blend.TooBig | 00021824 |
| 23 | Fillet Operation.Blend.NoCap | 00029289 |
| 18 | Chamfer Operation.Blend.Unclosed | 00047613 |
| 16 | Fillet Operation.Blend.NotManifold | 00053161 |
| 13 | Sweep Operation.Sweep.UnsupportedPath | 00154717 |
| 11 | Extrude Operation.Boolean.NotManifold | 00189517 |
| 11 | Fillet Operation.Blend.Unsupported.Support | 00088895 |
| 11 | Hollow Operation.Offset.Collapses | 00004311 |
| 11 | Hollow Operation.Offset.VertexSplits | 00283742 |
| 9 | Chamfer Operation.Blend.NotManifold | 00198133 |
| 8 | Extrude Operation.Boolean.Unresolved | 00036324 |
| 8 | Fillet Operation.Blend.Unsupported.RunOut | 00196339 |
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
| 46 | Nurbs( | 00007767 |
| 14 | panic | 00004129 |
| 13 | Import(Fit { face | 00004391 |
| 12 | Import | 00157862 |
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
| 140 | volume | 00008265 |
| 30 | 2 bodies (2 solids) instead of 1 bodies (1 solids) | 00042600 |
| 28 | 1 bodies (1 solids) instead of 2 bodies (2 solids) | 00067951 |
| 12 | area | 00165475 |
| 7 | 1 bodies (1 solids) instead of 3 bodies (3 solids) | 00076476 |
| 7 | 2 bodies (2 solids) instead of 3 bodies (3 solids) | 00012986 |
| 7 | 3 bodies (3 solids) instead of 2 bodies (2 solids) | 00023309 |
| 5 | 5 bodies (5 solids) instead of 4 bodies (4 solids) | 00044002 |
| 3 | 1 bodies (1 solids) instead of 4 bodies (4 solids) | 00405817 |
| 3 | 1 bodies (1 solids) instead of 6 bodies (6 solids) | 00364778 |
| 3 | 3 bodies (3 solids) instead of 1 bodies (1 solids) | 00005221 |
| 3 | centroid [- | 00345060 |
| 2 | 1 bodies (1 solids) instead of 9 bodies (9 solids) | 00319081 |
| 2 | 3 bodies (3 solids) instead of 9 bodies (9 solids) | 00496136 |
| 2 | 5 bodies (5 solids) instead of 6 bodies (6 solids) | 00371412 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00495736 | 128502 | Correct |
| 00463446 | 114640 | Correct |
| 00184006 | 93085 | Invalid |
| 00719303 | 90864 | TranslationFailed |
| 00390656 | 89925 | Built |
| 00569180 | 75851 | Correct |
| 00249995 | 62845 | Invalid |
| 00037756 | 57688 | ReferenceFailed |
| 00392406 | 55868 | ReferenceFailed |
| 00381597 | 50743 | Correct |
| 00392107 | 44774 | ReferenceFailed |
| 00451889 | 39317 | Correct |
| 00392964 | 36769 | Correct |
| 00270055 | 28610 | FeatureFailed |
| 00964366 | 28445 | ReferenceFailed |
