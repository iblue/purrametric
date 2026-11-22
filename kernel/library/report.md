# Library

10000 parts, 9302 supported.

| Outcome | Parts |
|---|---|
| Bug | 16 |
| Built | 182 |
| Correct | 8379 |
| FeatureFailed | 452 |
| Invalid | 38 |
| ReferenceFailed | 57 |
| Timeout | 6 |
| TranslationFailed | 172 |
| Unsupported | 698 |

Correct among the supported parts: 90.1 %.

## Regressions

- 00710981: a body named so: makeQuery SWEPT_BODY

1 regressions, 291 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 198 | an imprint edge named by the order of intersections | 00007485 |
| 56 | imprint of model geometry makeQuery IMPRINT | 00002289 |
| 48 | edge query makeQuery SWEPT_EDGE | 00006068 |
| 27 | a region closed by the face of the sketch | 00033431 |
| 26 | an imprint edge named by the order of many intersections | 00001973 |
| 25 | an imprint edge that bounds no region | 00033645 |
| 23 | loft point section | 00057555 |
| 21 | cPoint | 00287857 |
| 20 | transform transformType SCALE_UNIFORMLY | 00055488 |
| 16 | loft startCondition | 00044773 |
| 13 | circularPattern patternType PatternType.FACE | 00112703 |
| 11 | edge query makeQuery MID_CAP_EDGE | 00014088 |
| 11 | extrude hasOffset true | 00323958 |
| 11 | sweep path makeQuery CAP_EDGE | 00045665 |
| 9 | edge query of a hole makeQuery SWEPT_EDGE | 00063535 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 66 | an edge or a face named so | 00005382 |
| 26 | a face named so | 00007418 |
| 17 | a region | 00053336 |
| 17 | the projection of a face | 00082825 |
| 7 | a body named so | 00007010 |
| 7 | an entity a sketch has | 00028914 |
| 5 | the plane of a sketch | 00262884 |
| 4 | a single plane named so | 00278919 |
| 3 | an entity of a sketch | 00194650 |
| 3 | cap edges that meet in one vertex | 00182030 |
| 3 | no feature F | 00502478 |
| 2 | a line named so | 00035758 |
| 2 | an original set | 00525224 |
| 1 | ')' at | 00903030 |
| 1 | Extrude | 00081238 |

## FeatureFailed

| Parts | Reason | Example |
|---|---|---|
| 41 | Hollow Operation.Offset.SurfaceEnds | 00003888 |
| 37 | Fillet Operation.Blend.Unclosed | 00009508 |
| 32 | Fillet Operation.Blend.TooBig | 00021824 |
| 20 | Fillet Operation.Blend.NoCap | 00029289 |
| 19 | Fillet Operation.Blend.NotManifold | 00053161 |
| 17 | Chamfer Operation.Blend.Unclosed | 00047613 |
| 13 | Sweep Operation.Sweep.UnsupportedPath | 00154717 |
| 12 | Fillet Operation.Blend.Unsupported.RunOut | 00088684 |
| 12 | Hollow Operation.Offset.VertexSplits | 00283742 |
| 12 | Sketch Sketch.Degenerate | 00034623 |
| 11 | Chamfer Operation.Blend.NotManifold | 00198133 |
| 11 | Fillet Operation.Blend.Unsupported.Support | 00088895 |
| 11 | Hollow Operation.Offset.Collapses | 00004311 |
| 10 | Extrude Operation.Boolean.NotManifold | 00189517 |
| 10 | Extrude Operation.Boolean.Unresolved | 00036324 |

## Bug

| Parts | Reason | Example |
|---|---|---|
| 3 | Extrude Internal.Inconsistent | 00322837 |
| 3 | Fillet Internal.Unspecified | 00161552 |
| 2 | Extrude Internal.Check | 00155660 |
| 2 | Fillet Internal.Check | 00126663 |
| 1 | Chamfer Internal.Check | 00324137 |
| 1 | Extrude Internal.Unspecified | 00147095 |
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
| 17 | Import(Fit { face | 00004391 |
| 14 | Import | 00157862 |
| 6 | panic | 00285567 |
| 5 | Import(OutOfTolerance { cell | 00037756 |
| 4 | Import(VertexOffCurve { edge | 00330491 |
| 3 | Import(Unbounded( | 00316657 |
| 3 | invalid | 00029066 |
| 1 | Import(EmptyEdge( | 00281660 |
| 1 | Import(Seam( | 00723529 |
| 1 | Nurbs( | 00295205 |
| 1 | Unsupported( | 00265262 |
| 1 | a sliver of volume | 00008413 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 91 | volume | 00008265 |
| 12 | 1 bodies (1 solids) instead of 2 bodies (2 solids) | 00237755 |
| 11 | 2 bodies (2 solids) instead of 1 bodies (1 solids) | 00160388 |
| 10 | area | 00183106 |
| 6 | 2 bodies (2 solids) instead of 3 bodies (3 solids) | 00057299 |
| 4 | centroid [ | 00522812 |
| 2 | 1 bodies (1 solids) instead of 3 bodies (3 solids) | 00190320 |
| 2 | 3 bodies (3 solids) instead of 1 bodies (1 solids) | 00005221 |
| 2 | 3 bodies (3 solids) instead of 9 bodies (9 solids) | 00496136 |
| 2 | 5 bodies (5 solids) instead of 4 bodies (4 solids) | 00044002 |
| 2 | 5 bodies (5 solids) instead of 6 bodies (6 solids) | 00371412 |
| 2 | 7 bodies (7 solids) instead of 6 bodies (6 solids) | 00178263 |
| 2 | 8 bodies (8 solids) instead of 9 bodies (9 solids) | 00138138 |
| 2 | 9 bodies (9 solids) instead of 19 bodies (19 solids) | 00661083 |
| 2 | centroid [- | 00345060 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00495736 | 125656 | Correct |
| 00184006 | 106196 | Invalid |
| 00463446 | 100181 | Correct |
| 00320200 | 96568 | FeatureFailed |
| 00719303 | 95449 | TranslationFailed |
| 00037756 | 78676 | ReferenceFailed |
| 00249995 | 74197 | Invalid |
| 00023477 | 73858 | Correct |
| 00402952 | 73801 | FeatureFailed |
| 00569180 | 72802 | Correct |
| 00826014 | 70363 | Correct |
| 00390656 | 41846 | Built |
| 00082454 | 39745 | Correct |
| 00464523 | 37487 | FeatureFailed |
| 00522812 | 34531 | Built |
