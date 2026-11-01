# Library

10000 parts, 4167 supported.

| Outcome | Parts |
|---|---|
| Built | 90 |
| Correct | 3754 |
| FeatureFailed | 102 |
| ReferenceFailed | 10 |
| TranslationFailed | 211 |
| Unsupported | 5833 |

Correct among the supported parts: 90.1 %.

## Regressions


0 regressions, 7 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 902 | revolve | 00000161 |
| 520 | extrude endBound BoundingType.THROUGH_ALL | 00001406 |
| 505 | skFitSpline | 00004129 |
| 438 | cPlane | 00002526 |
| 424 | chamfer | 00001183 |
| 362 | a region closed by the face of the sketch | 00002289 |
| 312 | hole | 00010527 |
| 239 | skText | 00012224 |
| 226 | shell | 00000316 |
| 193 | face query makeQuery IMPRINT | 00003810 |
| 141 | extrude endBound BoundingType.UP_TO_NEXT | 00001625 |
| 138 | extrude endBound BoundingType.UP_TO_SURFACE | 00003569 |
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
| 18 | Fillet Operation.Blend.TooBig | 00010429 |
| 12 | Fillet Operation.Blend.CannotExtend | 00027007 |
| 10 | Fillet Operation.Blend.IntersectionFailed | 00032662 |
| 10 | Fillet Operation.Blend.Unclosed | 00040387 |
| 8 | Fillet Operation.Blend.Unsupported.Strip | 00353980 |
| 6 | Fillet Operation.Blend.CornerFailed | 00240492 |
| 5 | Fillet Operation.Blend.NoCap | 00204042 |
| 4 | Fillet Operation.Blend.Breakthrough | 00206741 |
| 4 | Fillet Operation.Blend.Unsupported.Overflow | 00009641 |
| 4 | Fillet Operation.Blend.Unsupported.Ring | 00057004 |
| 3 | Fillet Operation.Blend.ConsumesBody | 00289437 |
| 3 | Fillet Operation.Blend.NotManifold | 00002062 |
| 2 | Extrude Operation.Boolean.BelowMinimumSize | 00063226 |
| 2 | Extrude Operation.Boolean.IntersectionFailed.NotConverged | 00228461 |
| 2 | Extrude Operation.Boolean.NotManifold | 00189517 |

## ReferenceFailed

| Parts | Reason | Example |
|---|---|---|
| 5 | Import(OutOfTolerance { cell | 00254756 |
| 5 | Import(VertexOffCurve { edge | 00306480 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 48 | volume | 00008413 |
| 32 | area | 00006870 |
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
| 00546993 | 6572 | Correct |
| 00751904 | 5328 | Unsupported |
| 00536217 | 3189 | Correct |
| 00229646 | 2604 | Unsupported |
| 00770925 | 2300 | Unsupported |
| 00264791 | 2299 | FeatureFailed |
| 00898553 | 2214 | Correct |
| 00735373 | 1508 | Unsupported |
| 00010215 | 1495 | Correct |
| 00331860 | 1349 | Correct |
| 00825783 | 1334 | Correct |
| 00126918 | 1302 | Correct |
| 00925893 | 1239 | Correct |
| 00285381 | 1103 | Correct |
| 00013974 | 1053 | Correct |
