# Library

10000 parts, 5167 supported.

| Outcome | Parts |
|---|---|
| Built | 105 |
| Correct | 4420 |
| FeatureFailed | 76 |
| Invalid | 1 |
| ReferenceFailed | 394 |
| TranslationFailed | 171 |
| Unsupported | 4833 |

Correct among the supported parts: 85.5 %.

## Regressions


0 regressions, 45 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 545 | chamfer | 00001183 |
| 524 | cPlane | 00002062 |
| 512 | skFitSpline | 00004129 |
| 379 | hole | 00010527 |
| 272 | shell | 00000316 |
| 259 | skText | 00012224 |
| 222 | face query makeQuery IMPRINT | 00003810 |
| 183 | extrude endBound BoundingType.UP_TO_SURFACE | 00003569 |
| 171 | extrude endBound BoundingType.UP_TO_NEXT | 00001625 |
| 139 | an imprint face that names several regions | 00008265 |
| 137 | extrude surfaceEntities qUnion | 00002418 |
| 131 | assignVariable | 00033645 |
| 131 | imprint of model geometry makeQuery IMPRINT | 00008596 |
| 116 | an imprint edge named by the order of intersections | 00007485 |
| 108 | region query makeQuery CAP_FACE | 00002598 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 137 | an edge or a face named so | 00004952 |
| 15 | an entity a sketch has | 00039647 |
| 4 | a face named so | 00187844 |
| 4 | a region | 00074927 |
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
| 26 | Fillet Operation.Blend.Unclosed | 00051416 |
| 7 | Fillet Operation.Blend.TooBig | 00014088 |
| 5 | Fillet Operation.Blend.IntersectionFailed | 00264791 |
| 5 | Fillet Operation.Blend.NoCap | 00360589 |
| 5 | Fillet Operation.Blend.NotManifold | 00311977 |
| 4 | Extrude Operation.Boolean.NotManifold | 00189517 |
| 4 | Fillet Operation.Blend.Unsupported.RunOut | 00175349 |
| 3 | Fillet Operation.Blend.Breakthrough | 00206741 |
| 2 | Extrude Check.EdgeTooShort | 00186883 |
| 2 | Fillet Operation.Blend.CannotExtend | 00693114 |
| 2 | Fillet Operation.Blend.Unsupported.Support | 00365325 |
| 2 | Fillet Operation.Blend.Unsupported.Surface | 00009641 |
| 1 | Extrude Operation.Sweep.TooShort | 00685670 |
| 1 | Extrude Sketch.BelowMinimumSize | 00964094 |
| 1 | Fillet Operation.Blend.Unsupported.Overflow | 00866357 |

## Invalid

| Parts | Reason | Example |
|---|---|---|
| 1 | Revolve | 00124464 |

## ReferenceFailed

| Parts | Reason | Example |
|---|---|---|
| 223 | Unsupported( | 00001406 |
| 160 | Nurbs( | 00000716 |
| 9 | Import(VertexOffCurve { edge | 00085200 |
| 2 | Import(OutOfTolerance { cell | 00367231 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 63 | volume | 00026284 |
| 9 | 2 bodies (2 solids) instead of 1 solids | 00005667 |
| 9 | area | 00004241 |
| 3 | 1 bodies (1 solids) instead of 2 solids | 00218348 |
| 2 | 2 bodies (2 solids) instead of 3 solids | 00012830 |
| 2 | 3 bodies (3 solids) instead of 1 solids | 00057438 |
| 2 | 5 bodies (5 solids) instead of 1 solids | 00013278 |
| 2 | 6 bodies (6 solids) instead of 1 solids | 00196760 |
| 1 | 1 bodies (1 solids) instead of 3 solids | 00356208 |
| 1 | 10 bodies (10 solids) instead of 7 solids | 00010595 |
| 1 | 12 bodies (12 solids) instead of 6 solids | 00982868 |
| 1 | 2 bodies (2 solids) instead of 4 solids | 00682855 |
| 1 | 2 bodies (2 solids) instead of 6 solids | 00698907 |
| 1 | 3 bodies (3 solids) instead of 4 solids | 00870141 |
| 1 | 38 bodies (38 solids) instead of 39 solids | 00139416 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00013409 | 25872 | Unsupported |
| 00546993 | 9334 | Correct |
| 00600312 | 6626 | Correct |
| 00229646 | 5419 | Unsupported |
| 00751904 | 5147 | Unsupported |
| 00124464 | 5085 | Invalid |
| 00898553 | 2560 | Correct |
| 00297916 | 2137 | Unsupported |
| 00010215 | 2074 | Correct |
| 00839344 | 1921 | Unsupported |
| 00730930 | 1898 | FeatureFailed |
| 00372350 | 1731 | FeatureFailed |
| 00061682 | 1595 | Unsupported |
| 00184386 | 1538 | Correct |
| 00825783 | 1456 | Correct |
