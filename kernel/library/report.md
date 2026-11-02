# Library

10000 parts, 4953 supported.

| Outcome | Parts |
|---|---|
| Bug | 17 |
| Built | 103 |
| Correct | 4379 |
| FeatureFailed | 147 |
| Invalid | 1 |
| ReferenceFailed | 144 |
| TranslationFailed | 162 |
| Unsupported | 5047 |

Correct among the supported parts: 88.4 %.

## Regressions


0 regressions, 625 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 523 | chamfer | 00001183 |
| 515 | cPlane | 00002062 |
| 510 | skFitSpline | 00004129 |
| 451 | a region closed by the face of the sketch | 00002289 |
| 358 | hole | 00010527 |
| 263 | shell | 00000316 |
| 252 | skText | 00012224 |
| 212 | face query makeQuery IMPRINT | 00003810 |
| 176 | extrude endBound BoundingType.UP_TO_SURFACE | 00003569 |
| 160 | extrude endBound BoundingType.UP_TO_NEXT | 00001625 |
| 131 | assignVariable | 00033645 |
| 128 | extrude surfaceEntities qUnion | 00002418 |
| 127 | an imprint face that names several regions | 00008265 |
| 112 | an imprint edge named by the order of intersections | 00007485 |
| 111 | imprint of model geometry makeQuery IMPRINT | 00013409 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 129 | an edge or a face named so | 00004952 |
| 14 | an entity a sketch has | 00039647 |
| 6 | a region | 00074927 |
| 5 | a face named so | 00074274 |
| 3 | the plane of a sketch | 00262884 |
| 1 | ')' at | 00903030 |
| 1 | a single plane named so | 00715831 |
| 1 | no feature FblKMbQ | 00668220 |
| 1 | no feature FcdIcV | 00152712 |
| 1 | no feature FrM | 00212224 |

## FeatureFailed

| Parts | Reason | Example |
|---|---|---|
| 28 | Fillet Operation.Blend.Unclosed | 00040387 |
| 15 | Fillet Operation.Blend.IntersectionFailed | 00032662 |
| 14 | Fillet Operation.Blend.Unsupported.Strip | 00229964 |
| 13 | Fillet Operation.Blend.TooBig | 00014088 |
| 10 | Fillet Operation.Blend.Unsupported.Overflow | 00003437 |
| 8 | Fillet Operation.Blend.NoCap | 00058603 |
| 7 | Fillet Operation.Blend.CannotExtend | 00032969 |
| 7 | Fillet Operation.Blend.CornerFailed | 00240492 |
| 7 | Fillet Operation.Blend.Unsupported.Ring | 00057004 |
| 5 | Fillet Operation.Blend.Breakthrough | 00206741 |
| 4 | Fillet Operation.Blend.Unsupported.RunOut | 00175349 |
| 3 | Extrude Operation.Boolean.NotManifold | 00189517 |
| 3 | Extrude Sketch.BelowMinimumSize | 00193344 |
| 3 | Fillet Operation.Blend.ConsumesBody | 00289437 |
| 2 | Extrude Check.EdgeTooShort | 00186883 |

## Bug

| Parts | Reason | Example |
|---|---|---|
| 9 | Revolve Internal.Check | 00052683 |
| 3 | Extrude Internal.Inconsistent | 00268776 |
| 2 | Revolve Internal.Inconsistent | 00549639 |
| 1 | Extrude Internal.Check | 00110676 |
| 1 | Fillet Internal.Unspecified | 00103109 |
| 1 | Revolve Internal.Unspecified | 00829092 |

## Invalid

| Parts | Reason | Example |
|---|---|---|
| 1 | Revolve | 00843916 |

## ReferenceFailed

| Parts | Reason | Example |
|---|---|---|
| 98 | Unsupported( | 00026385 |
| 16 | panic | 00082683 |
| 12 | Import(OutOfTolerance { cell | 00026188 |
| 9 | Import(Fit { face | 00045122 |
| 7 | Import(VertexOffCurve { edge | 00306480 |
| 2 | Nurbs( | 00067828 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 48 | volume | 00008413 |
| 41 | area | 00004241 |
| 4 | 2 bodies (2 solids) instead of 1 solids | 00160388 |
| 1 | 1 bodies (1 solids) instead of 2 solids | 00863512 |
| 1 | 1 bodies (1 solids) instead of 4 solids | 00481651 |
| 1 | 2 bodies (2 solids) instead of 16 solids | 00223807 |
| 1 | 3 bodies (3 solids) instead of 1 solids | 00409914 |
| 1 | 3 bodies (3 solids) instead of 4 solids | 00405817 |
| 1 | 3 bodies (3 solids) instead of 9 solids | 00496136 |
| 1 | 34 bodies (34 solids) instead of 35 solids | 00139416 |
| 1 | 4 bodies (4 solids) instead of 14 solids | 00418760 |
| 1 | 7 bodies (7 solids) instead of 8 solids | 00835802 |
| 1 | 8 bodies (8 solids) instead of 9 solids | 00138138 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00546993 | 6554 | Correct |
| 00380763 | 6090 | ReferenceFailed |
| 00751904 | 4687 | Unsupported |
| 00620643 | 3764 | Built |
| 00646310 | 2508 | ReferenceFailed |
| 00229646 | 2447 | Unsupported |
| 00898553 | 2207 | Correct |
| 00945693 | 2188 | ReferenceFailed |
| 00297916 | 2187 | Unsupported |
| 00730930 | 2171 | FeatureFailed |
| 00372350 | 1878 | FeatureFailed |
| 00888582 | 1791 | Built |
| 00331860 | 1439 | Correct |
| 00013409 | 1434 | Unsupported |
| 00010215 | 1324 | Correct |
