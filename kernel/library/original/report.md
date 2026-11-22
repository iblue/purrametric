# Library

10000 parts, 7557 supported.

| Outcome | Parts |
|---|---|
| Bug | 7 |
| Built | 342 |
| Correct | 6140 |
| FeatureFailed | 241 |
| Invalid | 3 |
| ReferenceFailed | 734 |
| TranslationFailed | 90 |
| Unsupported | 2443 |

Correct among the supported parts: 81.2 %.

## Regressions


0 regressions, 2 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 565 | skFitSpline | 00004129 |
| 345 | shell | 00000316 |
| 332 | skText | 00009907 |
| 162 | an imprint face that names several regions | 00008265 |
| 146 | an imprint edge named by the order of intersections | 00007485 |
| 118 | transform | 00004391 |
| 101 | extrude hasDraft true | 00009109 |
| 91 | face disambiguation TDD | 00006543 |
| 75 | extrude second direction on the side of the first | 00008944 |
| 42 | edge query makeQuery SWEPT_EDGE | 00006068 |
| 39 | a region closed by the face of the sketch | 00022157 |
| 36 | imprint of model geometry makeQuery IMPRINT | 00002289 |
| 34 | skEllipticalArc | 00031269 |
| 27 | loft face section | 00016167 |
| 25 | fillet crossSection FilletCrossSection.CONIC | 00023477 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 41 | an edge or a face named so | 00012562 |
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
| 22 | Fillet Operation.Blend.Unclosed | 00039647 |
| 18 | Fillet Operation.Blend.TooBig | 00039521 |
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
| 5 | Revolve Operation.Sweep.AxisNotInPlane | 00140218 |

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
| 387 | Nurbs( | 00000716 |
| 236 | Unsupported( | 00001406 |
| 75 | Malformed( | 00002691 |
| 33 | NoSolid | 00090218 |
| 2 | panic | 00028825 |
| 1 | Import(VertexOffCurve { edge | 00725119 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 155 | volume | 00026284 |
| 34 | 2 bodies (2 solids) instead of 1 solids | 00005667 |
| 25 | 2 bodies (1 solids) instead of 1 solids | 00036121 |
| 20 | area | 00020283 |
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
| 00013409 | 62629 | ReferenceFailed |
| 00006379 | 54684 | Correct |
| 00007010 | 19574 | TranslationFailed |
| 00184895 | 14576 | Unsupported |
| 00856629 | 12062 | Invalid |
| 00297916 | 11813 | Correct |
| 00229646 | 10029 | Unsupported |
| 00124464 | 8884 | ReferenceFailed |
| 00940605 | 7541 | ReferenceFailed |
| 00452216 | 7472 | ReferenceFailed |
| 00398403 | 7127 | Correct |
| 00983168 | 6484 | Unsupported |
| 00283098 | 5958 | FeatureFailed |
| 00406808 | 5556 | ReferenceFailed |
| 00100012 | 5163 | Correct |
