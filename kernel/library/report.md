# Library

10000 parts, 5161 supported.

| Outcome | Parts |
|---|---|
| Built | 91 |
| Correct | 4693 |
| FeatureFailed | 76 |
| Invalid | 1 |
| ReferenceFailed | 128 |
| TranslationFailed | 172 |
| Unsupported | 4839 |

Correct among the supported parts: 90.9 %.

## Regressions


0 regressions, 52 improvements.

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
| 136 | extrude surfaceEntities qUnion | 00002418 |
| 131 | assignVariable | 00033645 |
| 131 | imprint of model geometry makeQuery IMPRINT | 00008596 |
| 116 | an imprint edge named by the order of intersections | 00007485 |
| 108 | region query makeQuery CAP_FACE | 00002598 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 138 | an edge or a face named so | 00004952 |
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
| 101 | Unsupported( | 00026385 |
| 12 | Import(OutOfTolerance { cell | 00026188 |
| 10 | Import(VertexOffCurve { edge | 00306480 |
| 2 | Nurbs( | 00067828 |
| 1 | Import(Fit { face | 00709511 |
| 1 | a sliver of volume | 00008413 |
| 1 | invalid | 00734643 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 49 | volume | 00024747 |
| 12 | 1 bodies (1 solids) instead of 2 solids | 00067951 |
| 6 | area | 00004241 |
| 3 | 1 bodies (1 solids) instead of 4 solids | 00405817 |
| 3 | 2 bodies (2 solids) instead of 1 solids | 00160388 |
| 2 | 1 bodies (1 solids) instead of 6 solids | 00364778 |
| 2 | 2 bodies (2 solids) instead of 3 solids | 00330760 |
| 2 | 5 bodies (5 solids) instead of 4 solids | 00307354 |
| 1 | 1 bodies (1 solids) instead of 3 solids | 00618622 |
| 1 | 1 bodies (1 solids) instead of 9 solids | 00803840 |
| 1 | 13 bodies (13 solids) instead of 15 solids | 00371960 |
| 1 | 2 bodies (2 solids) instead of 16 solids | 00223807 |
| 1 | 3 bodies (3 solids) instead of 9 solids | 00496136 |
| 1 | 35 bodies (35 solids) instead of 125 solids | 00126918 |
| 1 | 38 bodies (38 solids) instead of 35 solids | 00139416 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00546993 | 8828 | Correct |
| 00751904 | 5876 | Unsupported |
| 00380763 | 5788 | ReferenceFailed |
| 00229646 | 5714 | Unsupported |
| 00124464 | 4807 | Invalid |
| 00620643 | 3960 | Built |
| 00898553 | 2968 | Correct |
| 00646310 | 2751 | ReferenceFailed |
| 00945693 | 2732 | ReferenceFailed |
| 00888582 | 2307 | Correct |
| 00372350 | 2083 | FeatureFailed |
| 00297916 | 2060 | Unsupported |
| 00730930 | 2005 | FeatureFailed |
| 00839344 | 1925 | Unsupported |
| 00010215 | 1823 | Correct |
