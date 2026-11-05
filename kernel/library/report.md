# Library

10000 parts, 5151 supported.

| Outcome | Parts |
|---|---|
| Built | 89 |
| Correct | 4711 |
| FeatureFailed | 45 |
| ReferenceFailed | 131 |
| TranslationFailed | 175 |
| Unsupported | 4849 |

Correct among the supported parts: 91.5 %.

## Regressions


0 regressions, 18 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 549 | chamfer | 00001183 |
| 524 | cPlane | 00002062 |
| 512 | skFitSpline | 00004129 |
| 379 | hole | 00010527 |
| 274 | shell | 00000316 |
| 260 | skText | 00012224 |
| 223 | face query makeQuery IMPRINT | 00003810 |
| 183 | extrude endBound BoundingType.UP_TO_SURFACE | 00003569 |
| 171 | extrude endBound BoundingType.UP_TO_NEXT | 00001625 |
| 139 | an imprint face that names several regions | 00008265 |
| 136 | extrude surfaceEntities qUnion | 00002418 |
| 131 | assignVariable | 00033645 |
| 131 | imprint of model geometry makeQuery IMPRINT | 00008596 |
| 117 | an imprint edge named by the order of intersections | 00007485 |
| 108 | region query makeQuery CAP_FACE | 00002598 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 141 | an edge or a face named so | 00004952 |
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
| 7 | Fillet Operation.Blend.Unclosed | 00228579 |
| 6 | Fillet Operation.Blend.TooBig | 00014088 |
| 5 | Fillet Operation.Blend.IntersectionFailed | 00730930 |
| 5 | Fillet Operation.Blend.NoCap | 00360589 |
| 3 | Extrude Operation.Boolean.NotManifold | 00189517 |
| 3 | Fillet Operation.Blend.Breakthrough | 00206741 |
| 2 | Extrude Check.EdgeTooShort | 00186883 |
| 2 | Fillet Operation.Blend.CannotExtend | 00693114 |
| 2 | Fillet Operation.Blend.NotManifold | 00668421 |
| 2 | Fillet Operation.Blend.Unsupported.Support | 00365325 |
| 1 | Extrude Operation.Sweep.TooShort | 00685670 |
| 1 | Extrude Sketch.BelowMinimumSize | 00964094 |
| 1 | Fillet Operation.Blend.Unsupported.Overflow | 00866357 |
| 1 | Fillet Operation.Blend.Unsupported.Ring | 00104953 |
| 1 | Fillet Operation.Blend.Unsupported.Strip | 00610229 |

## ReferenceFailed

| Parts | Reason | Example |
|---|---|---|
| 102 | Unsupported( | 00009641 |
| 14 | Import(OutOfTolerance { cell | 00026188 |
| 10 | Import(VertexOffCurve { edge | 00306480 |
| 2 | Import(Fit { face | 00067828 |
| 1 | Nurbs( | 00806958 |
| 1 | a sliver of volume | 00008413 |
| 1 | invalid | 00734643 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 46 | volume | 00024747 |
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
| 00794911 | 23517 | FeatureFailed |
| 00546993 | 7353 | Correct |
| 00124464 | 6630 | Correct |
| 00380763 | 5746 | ReferenceFailed |
| 00229646 | 5641 | Unsupported |
| 00751904 | 5015 | Unsupported |
| 00898553 | 2653 | Correct |
| 00945693 | 2645 | ReferenceFailed |
| 00309251 | 2608 | ReferenceFailed |
| 00620643 | 2382 | Built |
| 00010215 | 2220 | Correct |
| 00013409 | 2136 | Unsupported |
| 00175349 | 2102 | Unsupported |
| 00839344 | 2054 | Unsupported |
| 00365514 | 1998 | ReferenceFailed |
