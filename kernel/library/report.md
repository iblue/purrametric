# Library

10000 parts, 5195 supported.

| Outcome | Parts |
|---|---|
| Bug | 1 |
| Built | 42 |
| Correct | 4686 |
| FeatureFailed | 156 |
| ReferenceFailed | 136 |
| TranslationFailed | 174 |
| Unsupported | 4805 |

Correct among the supported parts: 90.2 %.

## Regressions


0 regressions, 15 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 537 | chamfer | 00001183 |
| 521 | cPlane | 00002062 |
| 512 | skFitSpline | 00004129 |
| 376 | hole | 00010527 |
| 268 | shell | 00000316 |
| 257 | skText | 00012224 |
| 222 | face query makeQuery IMPRINT | 00003810 |
| 182 | extrude endBound BoundingType.UP_TO_SURFACE | 00003569 |
| 168 | extrude endBound BoundingType.UP_TO_NEXT | 00001625 |
| 135 | an imprint face that names several regions | 00008265 |
| 135 | extrude surfaceEntities qUnion | 00002418 |
| 131 | assignVariable | 00033645 |
| 128 | imprint of model geometry makeQuery IMPRINT | 00008596 |
| 115 | an imprint edge named by the order of intersections | 00007485 |
| 105 | region query makeQuery CAP_FACE | 00002598 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 138 | an edge or a face named so | 00004952 |
| 15 | an entity a sketch has | 00039647 |
| 6 | a region | 00074927 |
| 5 | a face named so | 00187844 |
| 3 | the plane of a sketch | 00262884 |
| 1 | ')' at | 00903030 |
| 1 | a single plane named so | 00715831 |
| 1 | no feature F | 00157960 |
| 1 | no feature FblKMbQ | 00668220 |
| 1 | no feature FcdIcV | 00152712 |
| 1 | no feature FrM | 00212224 |
| 1 | no point inside the region Sketch | 00740556 |

## FeatureFailed

| Parts | Reason | Example |
|---|---|---|
| 31 | Fillet Operation.Blend.Unclosed | 00040387 |
| 15 | Fillet Operation.Blend.IntersectionFailed | 00032662 |
| 15 | Fillet Operation.Blend.Unsupported.Strip | 00229964 |
| 14 | Fillet Operation.Blend.TooBig | 00014088 |
| 11 | Fillet Operation.Blend.NoCap | 00058603 |
| 10 | Fillet Operation.Blend.Unsupported.Overflow | 00003437 |
| 7 | Fillet Operation.Blend.CannotExtend | 00032969 |
| 7 | Fillet Operation.Blend.CornerFailed | 00240492 |
| 7 | Fillet Operation.Blend.Unsupported.Ring | 00057004 |
| 5 | Fillet Operation.Blend.Breakthrough | 00206741 |
| 4 | Fillet Operation.Blend.Unsupported.RunOut | 00175349 |
| 3 | Extrude Operation.Boolean.BelowMinimumSize | 00063226 |
| 3 | Fillet Operation.Blend.ConsumesBody | 00289437 |
| 3 | Sketch Sketch.IntersectionFailed | 00370291 |
| 2 | Extrude Check.EdgeTooShort | 00186883 |

## Bug

| Parts | Reason | Example |
|---|---|---|
| 1 | Extrude Internal.Inconsistent | 00772675 |

## ReferenceFailed

| Parts | Reason | Example |
|---|---|---|
| 100 | Unsupported( | 00026385 |
| 12 | Import(Fit { face | 00045122 |
| 12 | Import(OutOfTolerance { cell | 00026188 |
| 9 | Import(VertexOffCurve { edge | 00306480 |
| 2 | Nurbs( | 00067828 |
| 1 | a sliver of volume | 00008413 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 18 | volume | 00009032 |
| 9 | area | 00004241 |
| 4 | 2 bodies (2 solids) instead of 1 solids | 00160388 |
| 1 | 1 bodies (1 solids) instead of 2 solids | 00863512 |
| 1 | 1 bodies (1 solids) instead of 4 solids | 00481651 |
| 1 | 2 bodies (2 solids) instead of 16 solids | 00223807 |
| 1 | 3 bodies (3 solids) instead of 1 solids | 00379937 |
| 1 | 3 bodies (3 solids) instead of 2 solids | 00741640 |
| 1 | 3 bodies (3 solids) instead of 4 solids | 00405817 |
| 1 | 3 bodies (3 solids) instead of 9 solids | 00496136 |
| 1 | 34 bodies (34 solids) instead of 35 solids | 00139416 |
| 1 | 4 bodies (4 solids) instead of 14 solids | 00418760 |
| 1 | 5 bodies (5 solids) instead of 9 solids | 00141191 |
| 1 | 8 bodies (8 solids) instead of 9 solids | 00138138 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00546993 | 9455 | Correct |
| 00380763 | 6645 | ReferenceFailed |
| 00229646 | 6209 | Unsupported |
| 00751904 | 5675 | Unsupported |
| 00620643 | 4328 | Built |
| 00297916 | 3116 | Unsupported |
| 00126918 | 2762 | Correct |
| 00646310 | 2721 | ReferenceFailed |
| 00898553 | 2707 | Correct |
| 00010215 | 2560 | Correct |
| 00945693 | 2554 | ReferenceFailed |
| 00888582 | 2398 | Correct |
| 00372350 | 2395 | FeatureFailed |
| 00061682 | 2188 | Unsupported |
| 00730930 | 2155 | FeatureFailed |
