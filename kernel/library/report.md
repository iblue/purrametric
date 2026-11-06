# Library

10000 parts, 5265 supported.

| Outcome | Parts |
|---|---|
| Bug | 1 |
| Built | 100 |
| Correct | 4901 |
| FeatureFailed | 65 |
| ReferenceFailed | 148 |
| TranslationFailed | 50 |
| Unsupported | 4735 |

Correct among the supported parts: 93.1 %.

## Regressions


0 regressions, 0 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 582 | chamfer | 00001183 |
| 532 | skFitSpline | 00004129 |
| 397 | hole | 00010527 |
| 282 | shell | 00000316 |
| 273 | skText | 00012224 |
| 256 | face query makeQuery IMPRINT | 00003810 |
| 208 | extrude endBound BoundingType.UP_TO_SURFACE | 00003569 |
| 185 | extrude endBound BoundingType.UP_TO_NEXT | 00001625 |
| 140 | extrude surfaceEntities qUnion | 00002418 |
| 139 | an imprint face that names several regions | 00008265 |
| 137 | loft | 00007767 |
| 136 | imprint of model geometry makeQuery IMPRINT | 00008596 |
| 131 | assignVariable | 00033645 |
| 129 | sweep | 00002526 |
| 119 | an imprint edge named by the order of intersections | 00007485 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 27 | an edge or a face named so | 00047226 |
| 5 | a face named so | 00187844 |
| 4 | a region | 00074927 |
| 3 | the plane of a sketch | 00262884 |
| 2 | an entity a sketch has | 00141366 |
| 2 | no point inside the region Sketch | 00740556 |
| 1 | ')' at | 00903030 |
| 1 | a line named so | 00734220 |
| 1 | a single plane named so | 00715831 |
| 1 | no feature F | 00157960 |
| 1 | no feature FblKMbQ | 00668220 |
| 1 | no feature FcdIcV | 00152712 |
| 1 | no feature FrM | 00212224 |

## FeatureFailed

| Parts | Reason | Example |
|---|---|---|
| 14 | Fillet Operation.Blend.Unclosed | 00039647 |
| 9 | Fillet Operation.Blend.NoCap | 00126663 |
| 8 | Fillet Operation.Blend.TooBig | 00014088 |
| 5 | Fillet Operation.Blend.IntersectionFailed | 00730930 |
| 4 | Fillet Operation.Blend.CannotExtend | 00541491 |
| 3 | Extrude Operation.Boolean.NotManifold | 00189517 |
| 3 | Fillet Operation.Blend.Unsupported.Overflow | 00582579 |
| 3 | Fillet Operation.Blend.Unsupported.Strip | 00097879 |
| 2 | Extrude Check.EdgeTooShort | 00186883 |
| 2 | Fillet Operation.Blend.Breakthrough | 00225097 |
| 2 | Fillet Operation.Blend.NotManifold | 00504825 |
| 2 | Fillet Operation.Blend.Unsupported.Support | 00365325 |
| 1 | Extrude Operation.Sweep.TooShort | 00685670 |
| 1 | Extrude Sketch.BelowMinimumSize | 00964094 |
| 1 | Fillet Operation.Blend.Unsupported.Fold | 00770078 |

## Bug

| Parts | Reason | Example |
|---|---|---|
| 1 | Extrude Internal.Inconsistent | 00583889 |

## ReferenceFailed

| Parts | Reason | Example |
|---|---|---|
| 113 | Unsupported( | 00009641 |
| 17 | Import(OutOfTolerance { cell | 00026188 |
| 12 | Import(VertexOffCurve { edge | 00306480 |
| 2 | Import(Fit { face | 00067828 |
| 1 | Import(Seam( | 00723529 |
| 1 | Nurbs( | 00806958 |
| 1 | a sliver of volume | 00008413 |
| 1 | invalid | 00734643 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 53 | volume | 00024747 |
| 12 | 1 bodies (1 solids) instead of 2 solids | 00067951 |
| 9 | area | 00187239 |
| 4 | 2 bodies (2 solids) instead of 1 solids | 00160388 |
| 3 | 1 bodies (1 solids) instead of 4 solids | 00405817 |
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
| 00906876 | 16503 | Built |
| 00380763 | 12518 | ReferenceFailed |
| 00126663 | 9534 | FeatureFailed |
| 00546993 | 8212 | Correct |
| 00124464 | 6374 | Correct |
| 00229646 | 5938 | Unsupported |
| 00751904 | 5020 | Unsupported |
| 00620643 | 4198 | Built |
| 00646310 | 2854 | ReferenceFailed |
| 00067828 | 2725 | ReferenceFailed |
| 00945693 | 2695 | ReferenceFailed |
| 00898553 | 2694 | Correct |
| 00309251 | 2432 | ReferenceFailed |
| 00730930 | 2158 | FeatureFailed |
| 00365514 | 2001 | ReferenceFailed |
