# Library

10000 parts, 6105 supported.

| Outcome | Parts |
|---|---|
| Bug | 1 |
| Built | 200 |
| Correct | 5245 |
| FeatureFailed | 130 |
| Invalid | 1 |
| ReferenceFailed | 486 |
| TranslationFailed | 42 |
| Unsupported | 3895 |

Correct among the supported parts: 85.9 %.

## Regressions


0 regressions, 9 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 533 | skFitSpline | 00004129 |
| 306 | shell | 00000316 |
| 292 | skText | 00012224 |
| 280 | face query makeQuery IMPRINT | 00003810 |
| 222 | extrude endBound BoundingType.UP_TO_SURFACE | 00003569 |
| 199 | extrude endBound BoundingType.UP_TO_NEXT | 00001625 |
| 151 | extrude surfaceEntities qUnion | 00002418 |
| 149 | imprint of model geometry makeQuery IMPRINT | 00008596 |
| 141 | an imprint face that names several regions | 00008265 |
| 131 | assignVariable | 00033645 |
| 131 | sweep | 00002526 |
| 125 | an imprint edge named by the order of intersections | 00007485 |
| 122 | region query makeQuery CAP_FACE | 00002598 |
| 117 | mirror | 00010326 |
| 90 | transform | 00004391 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 23 | an edge or a face named so | 00047226 |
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
| 5 | Loft Operation.Boolean.IntersectionFailed.Unsupported | 00112403 |
| 4 | Fillet Operation.Blend.Unsupported.Overflow | 00368717 |
| 3 | Chamfer Operation.Blend.NoCap | 00163369 |
| 3 | Extrude Operation.Boolean.NotManifold | 00189517 |
| 3 | Fillet Operation.Blend.Breakthrough | 00225097 |
| 3 | Fillet Operation.Blend.Unsupported.RunOut | 00423471 |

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
| 268 | Nurbs( | 00000716 |
| 152 | Unsupported( | 00001406 |
| 63 | Malformed( | 00002691 |
| 2 | panic | 00028825 |
| 1 | Import(VertexOffCurve { edge | 00725119 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 128 | volume | 00004952 |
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
| 00518456 | 11596 | Correct |
| 00546993 | 7146 | Correct |
| 00751904 | 6398 | Unsupported |
| 00229646 | 4716 | Unsupported |
| 00940605 | 4681 | ReferenceFailed |
| 00600312 | 4479 | Correct |
| 00124464 | 3792 | ReferenceFailed |
| 00013409 | 3735 | Unsupported |
| 00398403 | 2868 | Correct |
| 00898553 | 2680 | Correct |
| 00839344 | 2559 | Unsupported |
| 00589301 | 2125 | FeatureFailed |
| 00825783 | 2014 | Correct |
| 00872922 | 1960 | Invalid |
| 00477789 | 1932 | ReferenceFailed |
