# Library

10000 parts, 6377 supported.

| Outcome | Parts |
|---|---|
| Bug | 1 |
| Built | 231 |
| Correct | 5422 |
| FeatureFailed | 142 |
| Invalid | 1 |
| ReferenceFailed | 531 |
| TranslationFailed | 49 |
| Unsupported | 3623 |

Correct among the supported parts: 85.0 %.

## Regressions


0 regressions, 0 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 537 | skFitSpline | 00004129 |
| 309 | shell | 00000316 |
| 297 | skText | 00009907 |
| 293 | face query makeQuery IMPRINT | 00003810 |
| 187 | imprint of model geometry makeQuery IMPRINT | 00008596 |
| 157 | extrude surfaceEntities qUnion | 00002418 |
| 143 | an imprint face that names several regions | 00008265 |
| 133 | sweep | 00002526 |
| 132 | mirror | 00010326 |
| 131 | assignVariable | 00033645 |
| 129 | an imprint edge named by the order of intersections | 00007485 |
| 129 | region query makeQuery CAP_FACE | 00002598 |
| 93 | transform | 00004391 |
| 87 | extrude hasDraft true | 00009109 |
| 82 | circularPattern | 00003075 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 25 | an edge or a face named so | 00047226 |
| 5 | a face named so | 00007418 |
| 5 | a region | 00074927 |
| 3 | the plane of a sketch | 00262884 |
| 2 | an entity a sketch has | 00141366 |
| 2 | no point inside the region Sketch | 00740556 |
| 1 | ')' at | 00903030 |
| 1 | a line named so | 00734220 |
| 1 | a single plane named so | 00715831 |
| 1 | cap edges that meet in one vertex | 00182030 |
| 1 | no feature F | 00673209 |
| 1 | no feature FCSgfiYEbyqsPuG_ | 00834456 |
| 1 | no feature FrM | 00212224 |

## FeatureFailed

| Parts | Reason | Example |
|---|---|---|
| 16 | Fillet Operation.Blend.Unclosed | 00039647 |
| 13 | Fillet Operation.Blend.NoCap | 00029289 |
| 12 | Chamfer Operation.Blend.Unclosed | 00065848 |
| 12 | Fillet Operation.Blend.TooBig | 00039521 |
| 7 | Fillet Operation.Blend.NotManifold | 00053161 |
| 6 | Fillet Operation.Blend.IntersectionFailed | 00086357 |
| 6 | Fillet Operation.Blend.Unsupported.Support | 00088895 |
| 5 | Chamfer Operation.Blend.NotManifold | 00423125 |
| 5 | Fillet Operation.Blend.CannotExtend | 00541491 |
| 5 | Loft Operation.Boolean.IntersectionFailed.NotConverged | 00184895 |
| 4 | Extrude Operation.Boolean.NotManifold | 00189517 |
| 4 | Extrude Operation.Boolean.Unresolved | 00007767 |
| 4 | Fillet Operation.Blend.Breakthrough | 00045858 |
| 4 | Fillet Operation.Blend.Unsupported.Overflow | 00368717 |
| 4 | Fillet Operation.Blend.Unsupported.RunOut | 00423471 |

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
| 293 | Nurbs( | 00000716 |
| 172 | Unsupported( | 00001406 |
| 63 | Malformed( | 00002691 |
| 2 | panic | 00028825 |
| 1 | Import(VertexOffCurve { edge | 00725119 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 149 | volume | 00004952 |
| 29 | area | 00032969 |
| 13 | 2 bodies (2 solids) instead of 1 solids | 00005667 |
| 6 | 1 bodies (1 solids) instead of 2 solids | 00042098 |
| 5 | 3 bodies (3 solids) instead of 1 solids | 00057438 |
| 3 | 5 bodies (5 solids) instead of 1 solids | 00013278 |
| 3 | 6 bodies (6 solids) instead of 1 solids | 00117399 |
| 2 | 1 bodies (1 solids) instead of 3 solids | 00127481 |
| 2 | 2 bodies (2 solids) instead of 3 solids | 00012830 |
| 1 | 10 bodies (10 solids) instead of 7 solids | 00010595 |
| 1 | 100 bodies (100 solids) instead of 1 solids | 00203957 |
| 1 | 12 bodies (12 solids) instead of 11 solids | 00994613 |
| 1 | 12 bodies (12 solids) instead of 6 solids | 00982868 |
| 1 | 2 bodies (2 solids) instead of 4 solids | 00682855 |
| 1 | 2 bodies (2 solids) instead of 6 solids | 00698907 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00940605 | 10697 | ReferenceFailed |
| 00013409 | 10195 | Unsupported |
| 00518456 | 9043 | Correct |
| 00546993 | 5811 | Correct |
| 00751904 | 4272 | Unsupported |
| 00229646 | 4016 | Unsupported |
| 00600312 | 3770 | Correct |
| 00124464 | 3667 | ReferenceFailed |
| 00898553 | 3304 | Correct |
| 00452216 | 3077 | ReferenceFailed |
| 00478865 | 2669 | FeatureFailed |
| 00398403 | 2606 | Correct |
| 00406808 | 2577 | ReferenceFailed |
| 00962276 | 2511 | ReferenceFailed |
| 00839344 | 2242 | Unsupported |
