# Library

10000 parts, 5210 supported.

| Outcome | Parts |
|---|---|
| Built | 183 |
| Correct | 4317 |
| FeatureFailed | 157 |
| ReferenceFailed | 378 |
| TranslationFailed | 175 |
| Unsupported | 4790 |

Correct among the supported parts: 82.9 %.

## Regressions


0 regressions, 7 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 538 | chamfer | 00001183 |
| 521 | cPlane | 00002062 |
| 512 | skFitSpline | 00004129 |
| 376 | hole | 00010527 |
| 268 | shell | 00000316 |
| 257 | skText | 00012224 |
| 221 | face query makeQuery IMPRINT | 00003810 |
| 182 | extrude endBound BoundingType.UP_TO_SURFACE | 00003569 |
| 169 | extrude endBound BoundingType.UP_TO_NEXT | 00001625 |
| 136 | extrude surfaceEntities qUnion | 00002418 |
| 135 | an imprint face that names several regions | 00008265 |
| 131 | assignVariable | 00033645 |
| 128 | imprint of model geometry makeQuery IMPRINT | 00008596 |
| 115 | an imprint edge named by the order of intersections | 00007485 |
| 105 | region query makeQuery CAP_FACE | 00002598 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 139 | an edge or a face named so | 00004952 |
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
| 15 | Fillet Operation.Blend.Unsupported.Strip | 00229964 |
| 14 | Fillet Operation.Blend.TooBig | 00014088 |
| 11 | Fillet Operation.Blend.NoCap | 00058603 |
| 10 | Fillet Operation.Blend.Unsupported.Overflow | 00003437 |
| 7 | Fillet Operation.Blend.CannotExtend | 00032969 |
| 7 | Fillet Operation.Blend.CornerFailed | 00240492 |
| 7 | Fillet Operation.Blend.Unsupported.Ring | 00057004 |
| 5 | Fillet Operation.Blend.Breakthrough | 00206741 |
| 4 | Fillet Operation.Blend.NotManifold | 00311977 |
| 4 | Fillet Operation.Blend.Unsupported.RunOut | 00175349 |
| 3 | Extrude Operation.Boolean.BelowMinimumSize | 00063226 |
| 3 | Fillet Operation.Blend.ConsumesBody | 00289437 |
| 3 | Sketch Sketch.IntersectionFailed | 00370291 |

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
| 112 | volume | 00024747 |
| 21 | 2 bodies (2 solids) instead of 1 solids | 00005667 |
| 8 | area | 00004241 |
| 5 | 1 bodies (1 solids) instead of 2 solids | 00218348 |
| 5 | 3 bodies (3 solids) instead of 1 solids | 00057438 |
| 4 | 6 bodies (6 solids) instead of 1 solids | 00196760 |
| 3 | 3 bodies (3 solids) instead of 2 solids | 00330760 |
| 2 | 2 bodies (2 solids) instead of 3 solids | 00012830 |
| 2 | 4 bodies (4 solids) instead of 2 solids | 00601044 |
| 2 | 5 bodies (5 solids) instead of 1 solids | 00013278 |
| 1 | 1 bodies (1 solids) instead of 3 solids | 00356208 |
| 1 | 10 bodies (10 solids) instead of 7 solids | 00010595 |
| 1 | 10 bodies (10 solids) instead of 9 solids | 00718651 |
| 1 | 12 bodies (12 solids) instead of 6 solids | 00982868 |
| 1 | 125 bodies (125 solids) instead of 35 solids | 00126918 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00546993 | 6203 | Correct |
| 00600312 | 4564 | Correct |
| 00751904 | 3456 | Unsupported |
| 00229646 | 3327 | Unsupported |
| 00898553 | 1994 | Correct |
| 00297916 | 1405 | Unsupported |
| 00730930 | 1357 | FeatureFailed |
| 00372350 | 1266 | FeatureFailed |
| 00839344 | 1138 | Unsupported |
| 00010215 | 1056 | Correct |
| 00013409 | 1041 | Unsupported |
| 00061682 | 1034 | Unsupported |
| 00925893 | 980 | Correct |
| 00825783 | 926 | Correct |
| 00124464 | 890 | FeatureFailed |
