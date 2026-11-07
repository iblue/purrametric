# Library

10000 parts, 6059 supported.

| Outcome | Parts |
|---|---|
| Bug | 1 |
| Built | 198 |
| Correct | 5236 |
| FeatureFailed | 114 |
| Invalid | 1 |
| ReferenceFailed | 468 |
| TranslationFailed | 41 |
| Unsupported | 3941 |

Correct among the supported parts: 86.4 %.

## Regressions


0 regressions, 693 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 533 | skFitSpline | 00004129 |
| 295 | shell | 00000316 |
| 292 | skText | 00012224 |
| 280 | face query makeQuery IMPRINT | 00003810 |
| 222 | extrude endBound BoundingType.UP_TO_SURFACE | 00003569 |
| 197 | extrude endBound BoundingType.UP_TO_NEXT | 00001625 |
| 149 | extrude surfaceEntities qUnion | 00002418 |
| 149 | imprint of model geometry makeQuery IMPRINT | 00008596 |
| 141 | an imprint face that names several regions | 00008265 |
| 139 | loft | 00007767 |
| 131 | assignVariable | 00033645 |
| 130 | sweep | 00002526 |
| 125 | an imprint edge named by the order of intersections | 00007485 |
| 121 | region query makeQuery CAP_FACE | 00002598 |
| 115 | mirror | 00010326 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 22 | an edge or a face named so | 00047226 |
| 4 | a region | 00074927 |
| 3 | a face named so | 00226182 |
| 3 | the plane of a sketch | 00262884 |
| 2 | an entity a sketch has | 00141366 |
| 2 | no point inside the region Sketch | 00740556 |
| 1 | ')' at | 00903030 |
| 1 | a line named so | 00734220 |
| 1 | a single plane named so | 00715831 |
| 1 | no feature F | 00673209 |
| 1 | no feature FrM | 00212224 |

## FeatureFailed

| Parts | Reason | Example |
|---|---|---|
| 15 | Fillet Operation.Blend.Unclosed | 00039647 |
| 11 | Fillet Operation.Blend.NoCap | 00116359 |
| 10 | Chamfer Operation.Blend.Unclosed | 00283917 |
| 9 | Fillet Operation.Blend.TooBig | 00039521 |
| 6 | Fillet Operation.Blend.IntersectionFailed | 00086357 |
| 6 | Fillet Operation.Blend.NotManifold | 00053161 |
| 5 | Chamfer Operation.Blend.NotManifold | 00423125 |
| 5 | Fillet Operation.Blend.CannotExtend | 00541491 |
| 5 | Fillet Operation.Blend.Unsupported.Support | 00088895 |
| 4 | Fillet Operation.Blend.Unsupported.Overflow | 00368717 |
| 3 | Extrude Operation.Boolean.NotManifold | 00189517 |
| 3 | Fillet Operation.Blend.Breakthrough | 00225097 |
| 3 | Fillet Operation.Blend.Unsupported.RunOut | 00423471 |
| 2 | Chamfer Operation.Blend.Breakthrough | 00020712 |
| 2 | Chamfer Operation.Blend.NoCap | 00163369 |

## Bug

| Parts | Reason | Example |
|---|---|---|
| 1 | Fillet Internal.Unspecified | 00161552 |

## Invalid

| Parts | Reason | Example |
|---|---|---|
| 1 | Extrude | 00872922 |

## ReferenceFailed

| Parts | Reason | Example |
|---|---|---|
| 257 | Nurbs( | 00000716 |
| 146 | Unsupported( | 00001406 |
| 62 | Malformed( | 00002691 |
| 2 | panic | 00028825 |
| 1 | Import(VertexOffCurve { edge | 00725119 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 126 | volume | 00004952 |
| 26 | area | 00032969 |
| 12 | 2 bodies (2 solids) instead of 1 solids | 00005667 |
| 6 | 1 bodies (1 solids) instead of 2 solids | 00042098 |
| 4 | 3 bodies (3 solids) instead of 1 solids | 00057438 |
| 2 | 2 bodies (2 solids) instead of 3 solids | 00012830 |
| 2 | 5 bodies (5 solids) instead of 1 solids | 00013278 |
| 2 | 6 bodies (6 solids) instead of 1 solids | 00196760 |
| 1 | 1 bodies (1 solids) instead of 3 solids | 00356208 |
| 1 | 10 bodies (10 solids) instead of 7 solids | 00010595 |
| 1 | 100 bodies (100 solids) instead of 1 solids | 00203957 |
| 1 | 12 bodies (12 solids) instead of 6 solids | 00982868 |
| 1 | 2 bodies (2 solids) instead of 4 solids | 00682855 |
| 1 | 2 bodies (2 solids) instead of 6 solids | 00698907 |
| 1 | 3 bodies (3 solids) instead of 4 solids | 00870141 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00013409 | 18255 | Unsupported |
| 00518456 | 8900 | Correct |
| 00546993 | 5402 | Correct |
| 00229646 | 4002 | Unsupported |
| 00600312 | 3860 | Correct |
| 00124464 | 3732 | ReferenceFailed |
| 00751904 | 2982 | Unsupported |
| 00398403 | 2193 | Correct |
| 00100012 | 1767 | Correct |
| 00898553 | 1693 | Correct |
| 00164463 | 1664 | ReferenceFailed |
| 00221914 | 1624 | Unsupported |
| 00589301 | 1432 | FeatureFailed |
| 00839344 | 1343 | Unsupported |
| 00175349 | 1315 | ReferenceFailed |
