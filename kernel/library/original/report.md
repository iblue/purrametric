# Library

10000 parts, 7580 supported.

| Outcome | Parts |
|---|---|
| Bug | 7 |
| Built | 345 |
| Correct | 6147 |
| FeatureFailed | 246 |
| Invalid | 3 |
| ReferenceFailed | 738 |
| TranslationFailed | 94 |
| Unsupported | 2420 |

Correct among the supported parts: 81.1 %.

## Regressions


0 regressions, 7 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 565 | skFitSpline | 00004129 |
| 345 | shell | 00000316 |
| 332 | skText | 00009907 |
| 163 | an imprint face that names several regions | 00008265 |
| 146 | an imprint edge named by the order of intersections | 00007485 |
| 119 | transform | 00004391 |
| 101 | extrude hasDraft true | 00009109 |
| 75 | extrude second direction on the side of the first | 00008944 |
| 44 | edge query makeQuery SWEPT_EDGE | 00006068 |
| 43 | edges a true dependency tells apart | 00009508 |
| 39 | a region closed by the face of the sketch | 00022157 |
| 36 | imprint of model geometry makeQuery IMPRINT | 00002289 |
| 34 | skEllipticalArc | 00031269 |
| 27 | loft face section | 00016167 |
| 25 | fillet crossSection FilletCrossSection.CONIC | 00023477 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 45 | an edge or a face named so | 00012562 |
| 13 | a face named so | 00007418 |
| 8 | a region | 00053336 |
| 4 | the plane of a sketch | 00262884 |
| 3 | a body named so | 00007010 |
| 3 | an entity a sketch has | 00141366 |
| 2 | cap edges that meet in one vertex | 00182030 |
| 2 | no feature F | 00502478 |
| 2 | no point inside the region Sketch | 00740556 |
| 1 | ')' at | 00903030 |
| 1 | Extrude | 00081238 |
| 1 | a line named so | 00734220 |
| 1 | a single plane named so | 00715831 |
| 1 | a sketch with curves | 00291471 |
| 1 | no feature FCSgfiYEbyqsPuG_ | 00834456 |

## FeatureFailed

| Parts | Reason | Example |
|---|---|---|
| 31 | Sweep Operation.Sweep.PathCorner | 00002526 |
| 24 | Fillet Operation.Blend.Unclosed | 00039647 |
| 19 | Fillet Operation.Blend.TooBig | 00039521 |
| 17 | Chamfer Operation.Blend.Unclosed | 00047613 |
| 15 | Fillet Operation.Blend.NoCap | 00029289 |
| 11 | Fillet Operation.Blend.NotManifold | 00053161 |
| 9 | Fillet Operation.Blend.Unsupported.Support | 00088895 |
| 8 | Extrude Operation.Boolean.NotManifold | 00189517 |
| 8 | Sweep Operation.Sweep.AxisNotInPlane | 00030209 |
| 6 | Extrude Parameter.EndPlaneNotAhead | 00056282 |
| 6 | Fillet Operation.Blend.Unsupported.Overflow | 00368717 |
| 6 | Fillet Operation.Blend.Unsupported.RunOut | 00423471 |
| 5 | Chamfer Operation.Blend.NoCap | 00055954 |
| 5 | Chamfer Operation.Blend.NotManifold | 00423125 |
| 5 | Fillet Operation.Blend.CannotExtend | 00237449 |

## Bug

| Parts | Reason | Example |
|---|---|---|
| 2 | Fillet Internal.Check | 00126663 |
| 2 | Fillet Internal.Unspecified | 00161552 |
| 1 | Chamfer Internal.Check | 00324137 |
| 1 | Extrude Internal.Check | 00155660 |
| 1 | Extrude Internal.Unspecified | 00147095 |

## Invalid

| Parts | Reason | Example |
|---|---|---|
| 2 | Extrude | 00472686 |
| 1 | Sweep | 00856629 |

## ReferenceFailed

| Parts | Reason | Example |
|---|---|---|
| 391 | Nurbs( | 00000716 |
| 236 | Unsupported( | 00001406 |
| 75 | Malformed( | 00002691 |
| 33 | NoSolid | 00090218 |
| 2 | panic | 00028825 |
| 1 | Import(VertexOffCurve { edge | 00725119 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 157 | volume | 00026284 |
| 34 | 2 bodies (2 solids) instead of 1 solids | 00005667 |
| 25 | 2 bodies (1 solids) instead of 1 solids | 00036121 |
| 21 | area | 00020283 |
| 13 | 1 bodies (1 solids) instead of 2 solids | 00025350 |
| 10 | 3 bodies (3 solids) instead of 1 solids | 00005221 |
| 8 | 5 bodies (5 solids) instead of 1 solids | 00013278 |
| 4 | 2 bodies (2 solids) instead of 3 solids | 00012830 |
| 4 | centroid [- | 00240492 |
| 3 | 1 bodies (1 solids) instead of 3 solids | 00127481 |
| 3 | 3 bodies (1 solids) instead of 1 solids | 00212927 |
| 3 | 3 bodies (2 solids) instead of 2 solids | 00271621 |
| 3 | 3 bodies (3 solids) instead of 2 solids | 00096676 |
| 3 | 5 bodies (1 solids) instead of 1 solids | 00099635 |
| 3 | 5 bodies (4 solids) instead of 4 solids | 00024417 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00013409 | 38827 | ReferenceFailed |
| 00006379 | 20027 | Correct |
| 00940605 | 19780 | ReferenceFailed |
| 00546993 | 11671 | Correct |
| 00184895 | 10065 | Unsupported |
| 00297916 | 9521 | Correct |
| 00007010 | 8900 | TranslationFailed |
| 00589301 | 8340 | FeatureFailed |
| 00452216 | 7745 | ReferenceFailed |
| 00983168 | 7657 | Unsupported |
| 00229646 | 6060 | Unsupported |
| 00283098 | 5889 | FeatureFailed |
| 00398403 | 5832 | Correct |
| 00600312 | 5587 | Correct |
| 00898553 | 5495 | Correct |
