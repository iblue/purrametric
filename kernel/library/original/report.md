# Library

10000 parts, 7461 supported.

| Outcome | Parts |
|---|---|
| Bug | 7 |
| Built | 297 |
| Correct | 6138 |
| FeatureFailed | 234 |
| Invalid | 3 |
| ReferenceFailed | 694 |
| TranslationFailed | 88 |
| Unsupported | 2539 |

Correct among the supported parts: 82.3 %.

## Regressions


0 regressions, 153 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 565 | skFitSpline | 00004129 |
| 342 | shell | 00000316 |
| 329 | skText | 00009907 |
| 160 | an imprint face that names several regions | 00008265 |
| 146 | an imprint edge named by the order of intersections | 00007485 |
| 117 | transform | 00004391 |
| 101 | extrude hasDraft true | 00009109 |
| 92 | extrude bodyType ToolBodyType.SURFACE | 00001048 |
| 90 | face disambiguation TDD | 00006543 |
| 73 | extrude second direction on the side of the first | 00030910 |
| 42 | edge query makeQuery SWEPT_EDGE | 00006068 |
| 39 | a region closed by the face of the sketch | 00022157 |
| 36 | imprint of model geometry makeQuery IMPRINT | 00002289 |
| 34 | skEllipticalArc | 00031269 |
| 27 | loft face section | 00016167 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 40 | an edge or a face named so | 00012562 |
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
| 1 | no feature FCSgfiYEbyqsPuG_ | 00834456 |
| 1 | no feature FXLR | 00544374 |

## FeatureFailed

| Parts | Reason | Example |
|---|---|---|
| 31 | Sweep Operation.Sweep.PathCorner | 00002526 |
| 22 | Fillet Operation.Blend.Unclosed | 00039647 |
| 18 | Fillet Operation.Blend.TooBig | 00039521 |
| 17 | Chamfer Operation.Blend.Unclosed | 00047613 |
| 15 | Fillet Operation.Blend.NoCap | 00029289 |
| 10 | Fillet Operation.Blend.NotManifold | 00053161 |
| 9 | Fillet Operation.Blend.Unsupported.Support | 00088895 |
| 8 | Extrude Operation.Boolean.NotManifold | 00189517 |
| 8 | Sweep Operation.Sweep.AxisNotInPlane | 00030209 |
| 6 | Extrude Parameter.EndPlaneNotAhead | 00056282 |
| 6 | Fillet Operation.Blend.Unsupported.Overflow | 00368717 |
| 6 | Fillet Operation.Blend.Unsupported.RunOut | 00423471 |
| 5 | Chamfer Operation.Blend.NoCap | 00055954 |
| 5 | Chamfer Operation.Blend.NotManifold | 00423125 |
| 4 | Chamfer Operation.Blend.Breakthrough | 00020712 |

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
| 383 | Nurbs( | 00000716 |
| 233 | Unsupported( | 00001406 |
| 75 | Malformed( | 00002691 |
| 2 | panic | 00028825 |
| 1 | Import(VertexOffCurve { edge | 00725119 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 155 | volume | 00026284 |
| 34 | 2 bodies (2 solids) instead of 1 solids | 00005667 |
| 20 | area | 00020283 |
| 13 | 1 bodies (1 solids) instead of 2 solids | 00025350 |
| 10 | 3 bodies (3 solids) instead of 1 solids | 00005221 |
| 8 | 5 bodies (5 solids) instead of 1 solids | 00013278 |
| 4 | 2 bodies (2 solids) instead of 3 solids | 00012830 |
| 4 | centroid [- | 00240492 |
| 3 | 1 bodies (1 solids) instead of 3 solids | 00127481 |
| 3 | 3 bodies (3 solids) instead of 2 solids | 00096676 |
| 3 | 5 bodies (5 solids) instead of 4 solids | 00253169 |
| 3 | 6 bodies (6 solids) instead of 1 solids | 00117399 |
| 3 | 7 bodies (7 solids) instead of 1 solids | 00384666 |
| 2 | 11 bodies (11 solids) instead of 1 solids | 00131012 |
| 2 | 2 bodies (2 solids) instead of 4 solids | 00640514 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00013409 | 44973 | ReferenceFailed |
| 00006379 | 35246 | Correct |
| 00007010 | 20153 | TranslationFailed |
| 00546993 | 10626 | Correct |
| 00589301 | 9993 | FeatureFailed |
| 00940605 | 9463 | ReferenceFailed |
| 00184895 | 9157 | Unsupported |
| 00229646 | 7487 | Unsupported |
| 00124464 | 7333 | ReferenceFailed |
| 00452216 | 7295 | ReferenceFailed |
| 00297916 | 5973 | Correct |
| 00518456 | 5884 | Correct |
| 00600312 | 5785 | Correct |
| 00161552 | 3788 | Bug |
| 00678799 | 3761 | Correct |
