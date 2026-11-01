# Library

10000 parts, 4166 supported.

| Outcome | Parts |
|---|---|
| Built | 96 |
| Correct | 3745 |
| FeatureFailed | 104 |
| ReferenceFailed | 10 |
| TranslationFailed | 211 |
| Unsupported | 5834 |

Correct among the supported parts: 89.9 %.

## Regressions

- 00921937: a degenerate arc

1 regressions, 34 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 902 | revolve | 00000161 |
| 520 | extrude endBound BoundingType.THROUGH_ALL | 00001406 |
| 504 | skFitSpline | 00004129 |
| 438 | cPlane | 00002526 |
| 423 | chamfer | 00001183 |
| 362 | a region closed by the face of the sketch | 00002289 |
| 312 | hole | 00010527 |
| 239 | skText | 00012224 |
| 226 | shell | 00000316 |
| 191 | face query makeQuery IMPRINT | 00003810 |
| 140 | extrude endBound BoundingType.UP_TO_NEXT | 00001625 |
| 137 | extrude endBound BoundingType.UP_TO_SURFACE | 00003569 |
| 131 | assignVariable | 00033645 |
| 117 | an imprint face that names several regions | 00008265 |
| 114 | extrude surfaceEntities qUnion | 00002418 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 182 | an edge or a face named so | 00004952 |
| 10 | an entity a sketch has | 00039647 |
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
| 21 | Fillet Operation.Blend.Unsupported.Overflow | 00009641 |
| 14 | Fillet Operation.Blend.TooBig | 00010429 |
| 10 | Fillet Operation.Blend.Unclosed | 00040387 |
| 9 | Fillet Operation.Blend.IntersectionFailed | 00032662 |
| 8 | Fillet Operation.Blend.Unsupported.Strip | 00353980 |
| 6 | Fillet Operation.Blend.CornerFailed | 00240492 |
| 5 | Fillet Operation.Blend.NoCap | 00204042 |
| 4 | Fillet Operation.Blend.Breakthrough | 00206741 |
| 4 | Fillet Operation.Blend.Unsupported.Ring | 00057004 |
| 3 | Fillet Operation.Blend.CannotExtend | 00693114 |
| 3 | Fillet Operation.Blend.ConsumesBody | 00289437 |
| 3 | Fillet Operation.Blend.NotManifold | 00002062 |
| 2 | Extrude Operation.Boolean.BelowMinimumSize | 00063226 |
| 2 | Extrude Operation.Boolean.NotManifold | 00189517 |
| 2 | Extrude Sketch.BelowMinimumSize | 00193344 |

## ReferenceFailed

| Parts | Reason | Example |
|---|---|---|
| 5 | Import(OutOfTolerance { cell | 00254756 |
| 5 | Import(VertexOffCurve { edge | 00306480 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 53 | volume | 00008413 |
| 33 | area | 00006870 |
| 2 | 2 bodies (2 solids) instead of 1 solids | 00551518 |
| 1 | 1 bodies (1 solids) instead of 2 solids | 00863512 |
| 1 | 1 bodies (1 solids) instead of 4 solids | 00481651 |
| 1 | 2 bodies (2 solids) instead of 3 solids | 00863309 |
| 1 | 3 bodies (3 solids) instead of 9 solids | 00496136 |
| 1 | 34 bodies (34 solids) instead of 35 solids | 00139416 |
| 1 | 4 bodies (4 solids) instead of 14 solids | 00418760 |
| 1 | 7 bodies (7 solids) instead of 8 solids | 00835802 |
| 1 | 8 bodies (8 solids) instead of 9 solids | 00138138 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00546993 | 6156 | Correct |
| 00229646 | 2755 | Unsupported |
| 00898553 | 2079 | Correct |
| 00126918 | 1453 | Correct |
| 00825783 | 1421 | Correct |
| 00331860 | 1409 | Correct |
| 00010215 | 1403 | Correct |
| 00925893 | 1055 | Correct |
| 00050722 | 980 | Built |
| 00645045 | 951 | Built |
| 00100012 | 862 | Unsupported |
| 00502828 | 800 | Correct |
| 00110042 | 789 | Built |
| 00181296 | 780 | Built |
| 00709511 | 766 | Built |
