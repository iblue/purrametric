# Library

5000 parts, 3074 supported.

| Outcome | Parts |
|---|---|
| Built | 80 |
| Correct | 2900 |
| FeatureFailed | 65 |
| Invalid | 1 |
| ReferenceFailed | 2 |
| TranslationFailed | 26 |
| Unsupported | 1926 |

Correct among the supported parts: 94.3 %.

## Regressions


0 regressions, 435 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 258 | skFitSpline | 00034394 |
| 150 | skText | 00027112 |
| 139 | face query makeQuery IMPRINT | 00003810 |
| 131 | shell | 00000316 |
| 110 | extrude endBound BoundingType.UP_TO_SURFACE | 00003569 |
| 103 | extrude endBound BoundingType.UP_TO_NEXT | 00009907 |
| 73 | extrude surfaceEntities qUnion | 00002418 |
| 73 | loft | 00016167 |
| 70 | an imprint edge named by the order of intersections | 00007485 |
| 69 | sweep | 00012297 |
| 67 | an imprint face that names several regions | 00038908 |
| 64 | imprint of model geometry makeQuery IMPRINT | 00012126 |
| 61 | assignVariable | 00047109 |
| 57 | region query makeQuery CAP_FACE | 00002598 |
| 44 | circularPattern | 00005149 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 15 | an edge or a face named so | 00127147 |
| 2 | the plane of a sketch | 00262884 |
| 1 | ')' at | 00903030 |
| 1 | a face named so | 00226182 |
| 1 | a line named so | 00734220 |
| 1 | a region | 00074927 |
| 1 | a single plane named so | 00715831 |
| 1 | an entity a sketch has | 00671260 |
| 1 | no feature F | 00673209 |
| 1 | no feature FrM | 00212224 |
| 1 | no point inside the region Sketch | 00740556 |

## FeatureFailed

| Parts | Reason | Example |
|---|---|---|
| 8 | Fillet Operation.Blend.Unclosed | 00039647 |
| 7 | Fillet Operation.Blend.NoCap | 00116359 |
| 6 | Chamfer Operation.Blend.Unclosed | 00283917 |
| 5 | Fillet Operation.Blend.IntersectionFailed | 00086357 |
| 4 | Fillet Operation.Blend.Unsupported.Support | 00088895 |
| 3 | Chamfer Operation.Blend.NotManifold | 00472255 |
| 3 | Fillet Operation.Blend.NotManifold | 00178686 |
| 3 | Fillet Operation.Blend.TooBig | 00236234 |
| 3 | Fillet Operation.Blend.Unsupported.RunOut | 00423471 |
| 2 | Chamfer Operation.Blend.NoCap | 00163369 |
| 2 | Extrude Operation.Boolean.NotManifold | 00189517 |
| 2 | Fillet Operation.Blend.CannotExtend | 00541491 |
| 2 | Hole Operation.Boolean.Unresolved | 00238496 |
| 1 | Chamfer Operation.Blend.CannotExtend | 00395916 |
| 1 | Chamfer Operation.Blend.Unsupported.Overflow | 00565709 |

## Invalid

| Parts | Reason | Example |
|---|---|---|
| 1 | Extrude | 00872922 |

## ReferenceFailed

| Parts | Reason | Example |
|---|---|---|
| 1 | Import(VertexOffCurve { edge | 00330491 |
| 1 | invalid | 00734643 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 44 | volume | 00089597 |
| 13 | area | 00146218 |
| 7 | 1 bodies (1 solids) instead of 2 solids | 00067951 |
| 2 | 1 bodies (1 solids) instead of 6 solids | 00364778 |
| 2 | 2 bodies (2 solids) instead of 1 solids | 00551518 |
| 2 | 5 bodies (5 solids) instead of 4 solids | 00601044 |
| 1 | 1 bodies (1 solids) instead of 4 solids | 00481651 |
| 1 | 1 bodies (1 solids) instead of 5 solids | 00564680 |
| 1 | 13 bodies (13 solids) instead of 15 solids | 00371960 |
| 1 | 2 bodies (2 solids) instead of 16 solids | 00223807 |
| 1 | 3 bodies (3 solids) instead of 9 solids | 00496136 |
| 1 | 38 bodies (38 solids) instead of 35 solids | 00139416 |
| 1 | 4 bodies (4 solids) instead of 14 solids | 00418760 |
| 1 | 4 bodies (4 solids) instead of 6 solids | 00550102 |
| 1 | 5 bodies (5 solids) instead of 29 solids | 00772922 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00945693 | 15991 | Correct |
| 00806958 | 14950 | Correct |
| 00851599 | 10842 | Correct |
| 00822892 | 8761 | Correct |
| 00431181 | 7100 | Correct |
| 00175349 | 5197 | Correct |
| 00365514 | 4544 | Built |
| 00525448 | 3597 | Correct |
| 00560167 | 3134 | Correct |
| 00751904 | 2981 | Unsupported |
| 00309251 | 2734 | Built |
| 00580906 | 2639 | Correct |
| 00740955 | 2153 | Built |
| 00380763 | 2112 | Built |
| 00398403 | 2043 | Correct |
