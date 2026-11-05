# Library

10000 parts, 5118 supported.

| Outcome | Parts |
|---|---|
| Built | 125 |
| Correct | 4459 |
| FeatureFailed | 57 |
| ReferenceFailed | 431 |
| TranslationFailed | 46 |
| Unsupported | 4882 |

Correct among the supported parts: 87.1 %.

## Regressions


0 regressions, 23 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 556 | chamfer | 00001183 |
| 528 | cPlane | 00002062 |
| 512 | skFitSpline | 00004129 |
| 385 | hole | 00010527 |
| 276 | shell | 00000316 |
| 265 | skText | 00012224 |
| 224 | face query makeQuery IMPRINT | 00003810 |
| 184 | extrude endBound BoundingType.UP_TO_SURFACE | 00003569 |
| 171 | extrude endBound BoundingType.UP_TO_NEXT | 00001625 |
| 139 | an imprint face that names several regions | 00008265 |
| 137 | extrude surfaceEntities qUnion | 00002418 |
| 131 | assignVariable | 00033645 |
| 131 | imprint of model geometry makeQuery IMPRINT | 00008596 |
| 117 | an imprint edge named by the order of intersections | 00007485 |
| 108 | region query makeQuery CAP_FACE | 00002598 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 27 | an edge or a face named so | 00047226 |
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
| 12 | Fillet Operation.Blend.Unclosed | 00039647 |
| 8 | Fillet Operation.Blend.NoCap | 00222958 |
| 8 | Fillet Operation.Blend.TooBig | 00014088 |
| 5 | Fillet Operation.Blend.IntersectionFailed | 00730930 |
| 3 | Extrude Operation.Boolean.NotManifold | 00189517 |
| 3 | Fillet Operation.Blend.CannotExtend | 00541491 |
| 3 | Fillet Operation.Blend.Unsupported.Overflow | 00582579 |
| 2 | Extrude Check.EdgeTooShort | 00186883 |
| 2 | Fillet Operation.Blend.Unsupported.Strip | 00097879 |
| 2 | Fillet Operation.Blend.Unsupported.Support | 00365325 |
| 1 | Extrude Operation.Sweep.TooShort | 00685670 |
| 1 | Extrude Sketch.BelowMinimumSize | 00964094 |
| 1 | Fillet Operation.Blend.Breakthrough | 00225097 |
| 1 | Fillet Operation.Blend.NotManifold | 00681920 |
| 1 | Fillet Operation.Blend.Unsupported.Fold | 00770078 |

## ReferenceFailed

| Parts | Reason | Example |
|---|---|---|
| 226 | Unsupported( | 00001406 |
| 194 | Nurbs( | 00000716 |
| 9 | Import(VertexOffCurve { edge | 00085200 |
| 2 | Import(OutOfTolerance { cell | 00367231 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 78 | volume | 00004952 |
| 11 | area | 00032969 |
| 9 | 2 bodies (2 solids) instead of 1 solids | 00005667 |
| 4 | 1 bodies (1 solids) instead of 2 solids | 00042098 |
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
| 00013409 | 28715 | Unsupported |
| 00518456 | 14200 | Correct |
| 00546993 | 8975 | Correct |
| 00600312 | 6371 | Correct |
| 00229646 | 5970 | Unsupported |
| 00124464 | 5689 | ReferenceFailed |
| 00751904 | 5320 | Unsupported |
| 00898553 | 2838 | Correct |
| 00010215 | 2374 | Correct |
| 00839344 | 2111 | Unsupported |
| 00297916 | 2083 | Unsupported |
| 00730930 | 1924 | FeatureFailed |
| 00175349 | 1901 | Unsupported |
| 00061682 | 1756 | Unsupported |
| 00662785 | 1717 | Built |
