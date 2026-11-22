# Library

10000 parts, 9393 supported.

| Outcome | Parts |
|---|---|
| Bug | 17 |
| Built | 176 |
| Correct | 8508 |
| FeatureFailed | 449 |
| Invalid | 4 |
| ReferenceFailed | 53 |
| Timeout | 9 |
| TranslationFailed | 177 |
| Unsupported | 607 |

Correct among the supported parts: 90.6 %.

## Regressions


0 regressions, 73 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 199 | an imprint edge named by the order of intersections | 00007485 |
| 51 | edge query makeQuery SWEPT_EDGE | 00006068 |
| 34 | imprint of model geometry makeQuery IMPRINT | 00002289 |
| 28 | a region closed by the face of the sketch | 00033431 |
| 26 | an imprint edge named by the order of many intersections | 00001973 |
| 21 | cPoint | 00287857 |
| 20 | transform transformType SCALE_UNIFORMLY | 00055488 |
| 19 | loft startCondition | 00044773 |
| 13 | circularPattern patternType PatternType.FACE | 00112703 |
| 11 | sweep path makeQuery CAP_EDGE | 00045665 |
| 9 | a true dependency on makeQuery INTERSECT | 00183269 |
| 9 | edge query of a hole makeQuery SWEPT_EDGE | 00063535 |
| 9 | edges a true dependency tells apart | 00014685 |
| 9 | plane entity qBodyType | 00090913 |
| 7 | body query makeQuery SPLIT | 00085780 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 70 | an edge or a face named so | 00005382 |
| 27 | a face named so | 00007418 |
| 17 | a region | 00061253 |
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
| 39 | Fillet Operation.Blend.Unclosed | 00009508 |
| 33 | Fillet Operation.Blend.TooBig | 00014088 |
| 18 | Fillet Operation.Blend.NotManifold | 00053161 |
| 17 | Chamfer Operation.Blend.Unclosed | 00047613 |
| 16 | Fillet Operation.Blend.NoCap | 00066274 |
| 13 | Sweep Operation.Sweep.UnsupportedPath | 00154717 |
| 12 | Fillet Operation.Blend.Unsupported.RunOut | 00088684 |
| 12 | Sketch Sketch.Degenerate | 00034623 |
| 11 | Chamfer Operation.Blend.NotManifold | 00198133 |
| 11 | Extrude Operation.Boolean.NotManifold | 00189517 |
| 11 | Fillet Operation.Blend.Unsupported.Support | 00088895 |
| 11 | Hollow Operation.Offset.Collapses | 00004311 |
| 11 | Hollow Operation.Offset.VertexSplits | 00283742 |
| 10 | Extrude Operation.Boolean.Unresolved | 00036324 |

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
| 1 | Extrude | 00472686 |
| 1 | Loft | 00776983 |
| 1 | Revolve | 00499912 |
| 1 | Sweep | 00856629 |

## ReferenceFailed

| Parts | Reason | Example |
|---|---|---|
| 24 | Import(Fit { face | 00004391 |
| 7 | panic | 00249995 |
| 5 | Import(OutOfTolerance { cell | 00037756 |
| 4 | Import(Unbounded( | 00184006 |
| 4 | Import(VertexOffCurve { edge | 00330491 |
| 3 | invalid | 00029066 |
| 2 | Nurbs( | 00295205 |
| 1 | Import(EmptyEdge( | 00281660 |
| 1 | Import(Seam( | 00723529 |
| 1 | Unsupported( | 00265262 |
| 1 | a sliver of volume | 00008413 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 88 | volume | 00008265 |
| 11 | 1 bodies (1 solids) instead of 2 bodies (2 solids) | 00237755 |
| 11 | area | 00183106 |
| 8 | 2 bodies (2 solids) instead of 1 bodies (1 solids) | 00237521 |
| 7 | 2 bodies (2 solids) instead of 3 bodies (3 solids) | 00057299 |
| 4 | centroid [ | 00522812 |
| 3 | 1 bodies (1 solids) instead of 3 bodies (3 solids) | 00190320 |
| 3 | centroid [- | 00345060 |
| 2 | 3 bodies (3 solids) instead of 1 bodies (1 solids) | 00005221 |
| 2 | 3 bodies (3 solids) instead of 9 bodies (9 solids) | 00496136 |
| 2 | 5 bodies (5 solids) instead of 6 bodies (6 solids) | 00371412 |
| 2 | 8 bodies (8 solids) instead of 9 bodies (9 solids) | 00138138 |
| 2 | 9 bodies (9 solids) instead of 19 bodies (19 solids) | 00661083 |
| 1 | 1 bodies (0 solids) instead of 2 bodies (0 solids) | 00748773 |
| 1 | 1 bodies (0 solids) instead of 3 bodies (0 solids) | 00410232 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00495736 | 184942 | Correct |
| 00249995 | 159526 | ReferenceFailed |
| 00463446 | 159308 | Correct |
| 00719303 | 120235 | TranslationFailed |
| 00569180 | 117723 | Correct |
| 00031474 | 96610 | Correct |
| 00037756 | 94022 | ReferenceFailed |
| 00390656 | 84896 | Built |
| 00023477 | 81941 | Correct |
| 00327696 | 67275 | Unsupported |
| 00188847 | 63636 | Correct |
| 00270055 | 60150 | FeatureFailed |
| 00330908 | 55605 | FeatureFailed |
| 00464523 | 54975 | FeatureFailed |
| 00451889 | 48768 | Correct |
