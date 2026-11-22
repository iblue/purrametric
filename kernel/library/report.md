# Library

10000 parts, 9129 supported.

| Outcome | Parts |
|---|---|
| Bug | 22 |
| Built | 283 |
| Correct | 8089 |
| FeatureFailed | 430 |
| Invalid | 34 |
| ReferenceFailed | 109 |
| Timeout | 4 |
| TranslationFailed | 158 |
| Unsupported | 871 |

Correct among the supported parts: 88.6 %.

## Regressions


0 regressions, 333 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 198 | an imprint edge named by the order of intersections | 00007485 |
| 82 | a region closed by the face of the sketch | 00007010 |
| 55 | imprint of model geometry makeQuery IMPRINT | 00002289 |
| 47 | edge query makeQuery SWEPT_EDGE | 00006068 |
| 42 | skEllipticalArc | 00031269 |
| 26 | an imprint edge named by the order of many intersections | 00001973 |
| 23 | loft point section | 00057555 |
| 21 | cPoint | 00287857 |
| 20 | a revolve axis of a sketch curve that is no line | 00076999 |
| 20 | transform transformType SCALE_UNIFORMLY | 00055488 |
| 19 | an imprint edge that bounds no region | 00033645 |
| 16 | extrude flatOperationType FlatOperationType.REMOVE | 00048799 |
| 15 | edge query makeQuery TWEAK_EDGE | 00081503 |
| 14 | loft startCondition | 00044773 |
| 13 | body query makeQuery SWEPT_BODY | 00051031 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 59 | an edge or a face named so | 00005382 |
| 29 | a face named so | 00007418 |
| 17 | the projection of a face | 00082825 |
| 12 | a region | 00053336 |
| 7 | an entity a sketch has | 00028914 |
| 5 | the plane of a sketch | 00262884 |
| 4 | a body named so | 00052750 |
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
| 41 | Hollow Operation.Offset.SurfaceEnds | 00003888 |
| 34 | Fillet Operation.Blend.Unclosed | 00009508 |
| 31 | Fillet Operation.Blend.TooBig | 00021824 |
| 23 | Fillet Operation.Blend.NoCap | 00029289 |
| 18 | Fillet Operation.Blend.NotManifold | 00053161 |
| 17 | Chamfer Operation.Blend.Unclosed | 00047613 |
| 13 | Sweep Operation.Sweep.UnsupportedPath | 00154717 |
| 12 | Hollow Operation.Offset.VertexSplits | 00283742 |
| 11 | Extrude Operation.Boolean.NotManifold | 00189517 |
| 11 | Fillet Operation.Blend.Unsupported.RunOut | 00088684 |
| 11 | Fillet Operation.Blend.Unsupported.Support | 00088895 |
| 11 | Hollow Operation.Offset.Collapses | 00004311 |
| 10 | Chamfer Operation.Blend.NotManifold | 00198133 |
| 9 | Extrude Operation.Boolean.Unresolved | 00036324 |
| 8 | Revolve Operation.Sweep.CrossesAxis | 00320570 |

## Bug

| Parts | Reason | Example |
|---|---|---|
| 5 | Extrude Internal.Unspecified | 00140449 |
| 3 | Extrude Internal.Inconsistent | 00322837 |
| 3 | Fillet Internal.Unspecified | 00161552 |
| 2 | Extrude Internal.Check | 00155660 |
| 2 | Fillet Internal.Check | 00126663 |
| 1 | Boolean Internal.Unspecified | 00168428 |
| 1 | Chamfer Internal.Check | 00324137 |
| 1 | Hollow Internal.Check | 00474069 |
| 1 | Loft Internal.Unspecified | 00358109 |
| 1 | Mirror Internal.Inconsistent | 00034394 |
| 1 | Mirror Internal.Unspecified | 00633159 |
| 1 | Sweep Internal.Inconsistent | 00188075 |

## Invalid

| Parts | Reason | Example |
|---|---|---|
| 31 | Extrude | 00127058 |
| 2 | Revolve | 00184006 |
| 1 | Sweep | 00856629 |

## ReferenceFailed

| Parts | Reason | Example |
|---|---|---|
| 53 | Nurbs( | 00007767 |
| 14 | Import(Fit { face | 00004391 |
| 13 | Import | 00157862 |
| 7 | Malformed( | 00067690 |
| 6 | panic | 00285567 |
| 4 | Import(OutOfTolerance { cell | 00673725 |
| 4 | Import(VertexOffCurve { edge | 00330491 |
| 3 | Import(Unbounded( | 00316657 |
| 2 | invalid | 00352558 |
| 1 | Import(EmptyEdge( | 00281660 |
| 1 | Import(Seam( | 00723529 |
| 1 | a sliver of volume | 00008413 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 145 | volume | 00008265 |
| 29 | 1 bodies (1 solids) instead of 2 bodies (2 solids) | 00067951 |
| 13 | 2 bodies (2 solids) instead of 1 bodies (1 solids) | 00160388 |
| 12 | area | 00165475 |
| 7 | 1 bodies (1 solids) instead of 3 bodies (3 solids) | 00076476 |
| 7 | 2 bodies (2 solids) instead of 3 bodies (3 solids) | 00012986 |
| 5 | 5 bodies (5 solids) instead of 4 bodies (4 solids) | 00044002 |
| 4 | centroid [ | 00522812 |
| 3 | 1 bodies (1 solids) instead of 4 bodies (4 solids) | 00405817 |
| 3 | 1 bodies (1 solids) instead of 6 bodies (6 solids) | 00364778 |
| 3 | centroid [- | 00345060 |
| 2 | 1 bodies (1 solids) instead of 9 bodies (9 solids) | 00319081 |
| 2 | 3 bodies (3 solids) instead of 1 bodies (1 solids) | 00005221 |
| 2 | 3 bodies (3 solids) instead of 2 bodies (2 solids) | 00668850 |
| 2 | 3 bodies (3 solids) instead of 9 bodies (9 solids) | 00496136 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00061147 | 174297 | ReferenceFailed |
| 00495736 | 119215 | Correct |
| 00463446 | 103771 | Correct |
| 00719303 | 89671 | TranslationFailed |
| 00184006 | 80926 | Invalid |
| 00569180 | 79513 | Correct |
| 00320200 | 76052 | FeatureFailed |
| 00826014 | 61248 | Correct |
| 00249995 | 57746 | Invalid |
| 00037756 | 55085 | ReferenceFailed |
| 00023477 | 51408 | Correct |
| 00464523 | 39787 | FeatureFailed |
| 00390656 | 31383 | Built |
| 00451889 | 30459 | Correct |
| 00846803 | 28706 | Correct |
