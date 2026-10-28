# Library

10000 parts, 4202 supported.

| Outcome | Parts |
|---|---|
| Bug | 7 |
| Built | 81 |
| Correct | 3712 |
| FeatureFailed | 186 |
| ReferenceFailed | 9 |
| TranslationFailed | 207 |
| Unsupported | 5798 |

Correct among the supported parts: 88.3 %.

## Regressions

- 00049931: 4 bodies (4 solids) instead of 1 solids
- 00336758: 3 bodies (3 solids) instead of 1 solids
- 00439489: an imprint edge named by the order of intersections
- 00786473: 3 bodies (3 solids) instead of 2 solids

4 regressions, 345 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 900 | revolve | 00000161 |
| 516 | extrude endBound BoundingType.THROUGH_ALL | 00001406 |
| 505 | skFitSpline | 00004129 |
| 434 | cPlane | 00002526 |
| 417 | chamfer | 00001183 |
| 361 | a region closed by the face of the sketch | 00002289 |
| 310 | hole | 00010527 |
| 238 | skText | 00012224 |
| 224 | shell | 00000316 |
| 191 | face query makeQuery IMPRINT | 00003810 |
| 141 | extrude endBound BoundingType.UP_TO_NEXT | 00001625 |
| 138 | extrude endBound BoundingType.UP_TO_SURFACE | 00003569 |
| 131 | assignVariable | 00033645 |
| 117 | an imprint face that names several regions | 00008265 |
| 114 | extrude surfaceEntities qUnion | 00002418 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 178 | an edge or a face named so | 00004952 |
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
| 29 | Fillet Operation.Blend.NoCap | 00032662 |
| 28 | Fillet Operation.Blend.Unsupported.Vertex | 00068122 |
| 25 | Fillet Operation.Blend.NotManifold | 00002062 |
| 19 | Fillet Operation.Blend.Unsupported.Surface | 00027007 |
| 18 | Fillet Operation.Blend.Unsupported.Overflow | 00009641 |
| 17 | Fillet Operation.Blend.Unsupported.Strip | 00264791 |
| 11 | Fillet Operation.Blend.TooBig | 00010429 |
| 10 | Fillet Operation.Blend.Unsupported.Support | 00051416 |
| 9 | Fillet Operation.Blend.Unsupported.Ring | 00057004 |
| 5 | Extrude Operation.Boolean.NotManifold | 00189517 |
| 4 | Extrude Operation.Boolean.IntersectionFailed.NotConverged | 00094002 |
| 4 | Fillet Operation.Blend.Unclosed | 00040387 |
| 2 | Extrude Operation.Boolean.BelowMinimumSize | 00063226 |
| 2 | Extrude Sketch.BelowMinimumSize | 00193344 |
| 1 | Extrude Operation.Sweep.TooShort | 00685670 |

## Bug

| Parts | Reason | Example |
|---|---|---|
| 3 | Extrude Internal.Inconsistent | 00314501 |
| 1 | Extrude Internal.Unspecified | 00483823 |
| 1 | Fillet Internal.Check | 00005580 |
| 1 | Fillet Internal.Inconsistent | 00600312 |
| 1 | Fillet Internal.Unspecified | 00518456 |

## ReferenceFailed

| Parts | Reason | Example |
|---|---|---|
| 5 | Import(VertexOffCurve { edge | 00306480 |
| 4 | Import(OutOfTolerance { cell | 00254756 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 40 | volume | 00008413 |
| 27 | area | 00006870 |
| 2 | 2 bodies (2 solids) instead of 1 solids | 00551518 |
| 2 | 4 bodies (4 solids) instead of 1 solids | 00049931 |
| 1 | 1 bodies (1 solids) instead of 2 solids | 00863512 |
| 1 | 1 bodies (1 solids) instead of 4 solids | 00481651 |
| 1 | 2 bodies (2 solids) instead of 3 solids | 00863309 |
| 1 | 3 bodies (3 solids) instead of 1 solids | 00336758 |
| 1 | 3 bodies (3 solids) instead of 2 solids | 00786473 |
| 1 | 3 bodies (3 solids) instead of 9 solids | 00496136 |
| 1 | 34 bodies (34 solids) instead of 35 solids | 00139416 |
| 1 | 4 bodies (4 solids) instead of 3 solids | 00349215 |
| 1 | 7 bodies (7 solids) instead of 8 solids | 00835802 |
| 1 | 8 bodies (8 solids) instead of 9 solids | 00138138 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00645815 | 14625 | Unsupported |
| 00673725 | 11189 | Bug |
| 00546993 | 5949 | Correct |
| 00228579 | 3321 | FeatureFailed |
| 00645045 | 3017 | Built |
| 00229646 | 2467 | Unsupported |
| 00181296 | 2130 | Built |
| 00898553 | 2024 | Correct |
| 00110042 | 1752 | Built |
| 00050722 | 1349 | Built |
| 00272177 | 1309 | ReferenceFailed |
| 00873203 | 1278 | Built |
| 00126918 | 1221 | Correct |
| 00010215 | 1198 | Correct |
| 00619732 | 1198 | Built |
