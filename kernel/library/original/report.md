# Library

10000 parts, 5208 supported.

| Outcome | Parts |
|---|---|
| Built | 125 |
| Correct | 4372 |
| FeatureFailed | 162 |
| ReferenceFailed | 378 |
| TranslationFailed | 171 |
| Unsupported | 4792 |

Correct among the supported parts: 83.9 %.

## Regressions

- 00712086: an imprint face that names several regions
- 00746066: an imprint face that names several regions
- 00828615: an imprint face that names several regions

3 regressions, 58 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 538 | chamfer | 00001183 |
| 521 | cPlane | 00002062 |
| 512 | skFitSpline | 00004129 |
| 375 | hole | 00010527 |
| 268 | shell | 00000316 |
| 257 | skText | 00012224 |
| 221 | face query makeQuery IMPRINT | 00003810 |
| 182 | extrude endBound BoundingType.UP_TO_SURFACE | 00003569 |
| 169 | extrude endBound BoundingType.UP_TO_NEXT | 00001625 |
| 138 | an imprint face that names several regions | 00008265 |
| 136 | extrude surfaceEntities qUnion | 00002418 |
| 131 | assignVariable | 00033645 |
| 128 | imprint of model geometry makeQuery IMPRINT | 00008596 |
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
| 27 | Fillet Operation.Blend.Unclosed | 00051416 |
| 16 | Fillet Operation.Blend.IntersectionFailed | 00032662 |
| 16 | Fillet Operation.Blend.Unsupported.Strip | 00229964 |
| 14 | Fillet Operation.Blend.TooBig | 00014088 |
| 11 | Fillet Operation.Blend.NoCap | 00058603 |
| 10 | Fillet Operation.Blend.Unsupported.Overflow | 00003437 |
| 8 | Fillet Operation.Blend.CornerFailed | 00240492 |
| 7 | Fillet Operation.Blend.CannotExtend | 00032969 |
| 7 | Fillet Operation.Blend.Unsupported.Ring | 00057004 |
| 5 | Fillet Operation.Blend.Breakthrough | 00206741 |
| 5 | Fillet Operation.Blend.NotManifold | 00140304 |
| 4 | Extrude Operation.Boolean.NotManifold | 00189517 |
| 4 | Fillet Operation.Blend.Unsupported.RunOut | 00175349 |
| 3 | Extrude Operation.Boolean.BelowMinimumSize | 00063226 |
| 3 | Fillet Operation.Blend.ConsumesBody | 00289437 |

## ReferenceFailed

| Parts | Reason | Example |
|---|---|---|
| 219 | Unsupported( | 00001406 |
| 139 | Nurbs( | 00000716 |
| 9 | Import(Fit { face | 00206306 |
| 9 | Import(VertexOffCurve { edge | 00085200 |
| 2 | Import(OutOfTolerance { cell | 00367231 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 77 | volume | 00026284 |
| 11 | 2 bodies (2 solids) instead of 1 solids | 00005667 |
| 7 | area | 00004241 |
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
| 00546993 | 10523 | Correct |
| 00600312 | 7155 | Correct |
| 00229646 | 5941 | Unsupported |
| 00751904 | 5106 | Unsupported |
| 00898553 | 2934 | Correct |
| 00297916 | 2107 | Unsupported |
| 00839344 | 1984 | Unsupported |
| 00010215 | 1958 | Correct |
| 00124464 | 1880 | FeatureFailed |
| 00372350 | 1860 | FeatureFailed |
| 00730930 | 1855 | FeatureFailed |
| 00013409 | 1810 | Unsupported |
| 00061682 | 1804 | Unsupported |
| 00100012 | 1718 | Unsupported |
| 00925893 | 1553 | Correct |
