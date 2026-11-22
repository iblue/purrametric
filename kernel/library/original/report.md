# Library

10000 parts, 7786 supported.

| Outcome | Parts |
|---|---|
| Bug | 9 |
| Built | 395 |
| Correct | 6252 |
| FeatureFailed | 258 |
| Invalid | 3 |
| ReferenceFailed | 763 |
| Timeout | 1 |
| TranslationFailed | 105 |
| Unsupported | 2214 |

Correct among the supported parts: 80.3 %.

## Regressions


0 regressions, 105 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 569 | skFitSpline | 00004129 |
| 348 | shell | 00000316 |
| 336 | skText | 00009907 |
| 167 | an imprint edge named by the order of intersections | 00007485 |
| 101 | extrude hasDraft true | 00009109 |
| 80 | extrude second direction on the side of the first | 00008944 |
| 47 | a region closed by the face of the sketch | 00022157 |
| 46 | edges a true dependency tells apart | 00009508 |
| 44 | edge query makeQuery SWEPT_EDGE | 00006068 |
| 38 | imprint of model geometry makeQuery IMPRINT | 00002289 |
| 34 | skEllipticalArc | 00031269 |
| 27 | loft face section | 00016167 |
| 26 | fillet crossSection FilletCrossSection.CONIC | 00023477 |
| 23 | faces a true dependency tells apart | 00006543 |
| 21 | an imprint edge named by the order of many intersections | 00001973 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 48 | an edge or a face named so | 00012562 |
| 20 | a face named so | 00007418 |
| 8 | a region | 00053336 |
| 4 | a body named so | 00007010 |
| 4 | an entity a sketch has | 00141366 |
| 4 | the plane of a sketch | 00262884 |
| 2 | cap edges that meet in one vertex | 00182030 |
| 2 | no feature F | 00502478 |
| 1 | ')' at | 00903030 |
| 1 | Extrude | 00081238 |
| 1 | a line named so | 00734220 |
| 1 | a single plane named so | 00715831 |
| 1 | a sketch with curves | 00291471 |
| 1 | no feature FCSgfiYEbyqsPuG_ | 00834456 |
| 1 | no feature FXLR | 00544374 |

## FeatureFailed

| Parts | Reason | Example |
|---|---|---|
| 31 | Sweep Operation.Sweep.PathCorner | 00002526 |
| 24 | Fillet Operation.Blend.Unclosed | 00039647 |
| 19 | Fillet Operation.Blend.TooBig | 00039521 |
| 18 | Chamfer Operation.Blend.Unclosed | 00047613 |
| 16 | Fillet Operation.Blend.NoCap | 00029289 |
| 12 | Fillet Operation.Blend.NotManifold | 00053161 |
| 9 | Extrude Operation.Boolean.NotManifold | 00189517 |
| 9 | Fillet Operation.Blend.Unsupported.Support | 00088895 |
| 9 | Sweep Operation.Sweep.AxisNotInPlane | 00030209 |
| 7 | Extrude Parameter.EndPlaneNotAhead | 00056282 |
| 6 | Fillet Operation.Blend.Unsupported.Overflow | 00368717 |
| 6 | Fillet Operation.Blend.Unsupported.RunOut | 00423471 |
| 5 | Chamfer Operation.Blend.NoCap | 00055954 |
| 5 | Chamfer Operation.Blend.NotManifold | 00423125 |
| 5 | Fillet Operation.Blend.CannotExtend | 00237449 |

## Bug

| Parts | Reason | Example |
|---|---|---|
| 3 | Fillet Internal.Unspecified | 00161552 |
| 2 | Fillet Internal.Check | 00126663 |
| 1 | Chamfer Internal.Check | 00324137 |
| 1 | Extrude Internal.Check | 00155660 |
| 1 | Extrude Internal.Inconsistent | 00773002 |
| 1 | Extrude Internal.Unspecified | 00147095 |

## Invalid

| Parts | Reason | Example |
|---|---|---|
| 2 | Extrude | 00472686 |
| 1 | Sweep | 00856629 |

## ReferenceFailed

| Parts | Reason | Example |
|---|---|---|
| 402 | Nurbs( | 00000716 |
| 246 | Unsupported( | 00001406 |
| 78 | Malformed( | 00002691 |
| 33 | NoSolid | 00090218 |
| 2 | panic | 00028825 |
| 1 | Import(EmptyEdge( | 00044002 |
| 1 | Import(VertexOffCurve { edge | 00725119 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 183 | volume | 00008265 |
| 39 | 2 bodies (2 solids) instead of 1 solids | 00005667 |
| 25 | 2 bodies (1 solids) instead of 1 solids | 00036121 |
| 23 | area | 00020283 |
| 14 | 1 bodies (1 solids) instead of 2 solids | 00025350 |
| 11 | 3 bodies (3 solids) instead of 1 solids | 00005221 |
| 9 | 5 bodies (5 solids) instead of 1 solids | 00013278 |
| 5 | centroid [- | 00240492 |
| 4 | 2 bodies (2 solids) instead of 3 solids | 00012830 |
| 4 | 3 bodies (3 solids) instead of 2 solids | 00096676 |
| 4 | 7 bodies (7 solids) instead of 1 solids | 00112062 |
| 3 | 1 bodies (1 solids) instead of 3 solids | 00127481 |
| 3 | 3 bodies (1 solids) instead of 1 solids | 00212927 |
| 3 | 3 bodies (2 solids) instead of 2 solids | 00271621 |
| 3 | 3 bodies (3 solids) instead of 4 solids | 00054295 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00013409 | 35504 | ReferenceFailed |
| 00940605 | 32841 | ReferenceFailed |
| 00184895 | 20925 | Unsupported |
| 00006379 | 19181 | Correct |
| 00126663 | 18003 | Bug |
| 00546993 | 16739 | Correct |
| 00898553 | 14585 | Correct |
| 00928241 | 11413 | FeatureFailed |
| 00589301 | 11341 | FeatureFailed |
| 00549129 | 11334 | FeatureFailed |
| 00007010 | 9841 | TranslationFailed |
| 00983168 | 9036 | Unsupported |
| 00518456 | 8832 | Correct |
| 00297916 | 7326 | Correct |
| 00452216 | 7300 | ReferenceFailed |
