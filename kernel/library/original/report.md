# Library

10000 parts, 5198 supported.

| Outcome | Parts |
|---|---|
| Built | 124 |
| Correct | 4375 |
| FeatureFailed | 149 |
| ReferenceFailed | 379 |
| TranslationFailed | 171 |
| Unsupported | 4802 |

Correct among the supported parts: 84.2 %.

## Regressions


0 regressions, 0 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 539 | chamfer | 00001183 |
| 524 | cPlane | 00002062 |
| 512 | skFitSpline | 00004129 |
| 375 | hole | 00010527 |
| 269 | shell | 00000316 |
| 257 | skText | 00012224 |
| 221 | face query makeQuery IMPRINT | 00003810 |
| 182 | extrude endBound BoundingType.UP_TO_SURFACE | 00003569 |
| 169 | extrude endBound BoundingType.UP_TO_NEXT | 00001625 |
| 138 | an imprint face that names several regions | 00008265 |
| 136 | extrude surfaceEntities qUnion | 00002418 |
| 131 | assignVariable | 00033645 |
| 129 | imprint of model geometry makeQuery IMPRINT | 00008596 |
| 116 | an imprint edge named by the order of intersections | 00007485 |
| 105 | region query makeQuery CAP_FACE | 00002598 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 135 | an edge or a face named so | 00004952 |
| 15 | an entity a sketch has | 00039647 |
| 6 | a region | 00074927 |
| 4 | a face named so | 00187844 |
| 3 | the plane of a sketch | 00262884 |
| 2 | no point inside the region Sketch | 00740556 |
| 1 | ')' at | 00903030 |
| 1 | a single plane named so | 00715831 |
| 1 | no feature F | 00157960 |
| 1 | no feature FblKMbQ | 00668220 |
| 1 | no feature FcdIcV | 00152712 |
| 1 | no feature FrM | 00212224 |

## FeatureFailed

| Parts | Reason | Example |
|---|---|---|
| 22 | Fillet Operation.Blend.Unclosed | 00051416 |
| 16 | Fillet Operation.Blend.IntersectionFailed | 00032662 |
| 16 | Fillet Operation.Blend.Unsupported.Strip | 00229964 |
| 12 | Fillet Operation.Blend.NoCap | 00058603 |
| 10 | Fillet Operation.Blend.TooBig | 00014088 |
| 8 | Fillet Operation.Blend.CornerFailed | 00240492 |
| 7 | Fillet Operation.Blend.CannotExtend | 00032969 |
| 7 | Fillet Operation.Blend.Unsupported.Ring | 00057004 |
| 6 | Fillet Operation.Blend.NotManifold | 00140304 |
| 5 | Fillet Operation.Blend.Breakthrough | 00206741 |
| 4 | Extrude Operation.Boolean.NotManifold | 00189517 |
| 4 | Fillet Operation.Blend.Unsupported.Overflow | 00416627 |
| 4 | Fillet Operation.Blend.Unsupported.RunOut | 00175349 |
| 3 | Extrude Operation.Boolean.BelowMinimumSize | 00063226 |
| 3 | Fillet Operation.Blend.ConsumesBody | 00289437 |

## ReferenceFailed

| Parts | Reason | Example |
|---|---|---|
| 219 | Unsupported( | 00001406 |
| 140 | Nurbs( | 00000716 |
| 9 | Import(Fit { face | 00206306 |
| 9 | Import(VertexOffCurve { edge | 00085200 |
| 2 | Import(OutOfTolerance { cell | 00367231 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 75 | volume | 00026284 |
| 11 | 2 bodies (2 solids) instead of 1 solids | 00005667 |
| 8 | area | 00004241 |
| 5 | 1 bodies (1 solids) instead of 2 solids | 00218348 |
| 2 | 2 bodies (2 solids) instead of 3 solids | 00012830 |
| 2 | 3 bodies (3 solids) instead of 1 solids | 00057438 |
| 2 | 3 bodies (3 solids) instead of 2 solids | 00741640 |
| 2 | 5 bodies (5 solids) instead of 1 solids | 00013278 |
| 2 | 6 bodies (6 solids) instead of 1 solids | 00196760 |
| 1 | 1 bodies (1 solids) instead of 3 solids | 00356208 |
| 1 | 10 bodies (10 solids) instead of 7 solids | 00010595 |
| 1 | 12 bodies (12 solids) instead of 6 solids | 00982868 |
| 1 | 15 bodies (15 solids) instead of 13 solids | 00371960 |
| 1 | 2 bodies (2 solids) instead of 4 solids | 00682855 |
| 1 | 2 bodies (2 solids) instead of 6 solids | 00698907 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00546993 | 10310 | Correct |
| 00600312 | 7595 | Correct |
| 00229646 | 5823 | Unsupported |
| 00751904 | 4996 | Unsupported |
| 00124464 | 3715 | FeatureFailed |
| 00898553 | 3645 | Correct |
| 00010215 | 3082 | Correct |
| 00100012 | 2978 | Unsupported |
| 00061682 | 2572 | Unsupported |
| 00013409 | 2508 | Unsupported |
| 00297916 | 2141 | Unsupported |
| 00106174 | 2013 | Correct |
| 00730930 | 1964 | FeatureFailed |
| 00839344 | 1878 | Unsupported |
| 00372350 | 1803 | FeatureFailed |
