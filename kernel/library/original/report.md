# Library

10000 parts, 7203 supported.

| Outcome | Parts |
|---|---|
| Bug | 6 |
| Built | 269 |
| Correct | 5985 |
| FeatureFailed | 215 |
| Invalid | 3 |
| ReferenceFailed | 657 |
| TranslationFailed | 68 |
| Unsupported | 2797 |

Correct among the supported parts: 83.1 %.

## Regressions


0 regressions, 211 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 562 | skFitSpline | 00004129 |
| 332 | shell | 00000316 |
| 324 | skText | 00009907 |
| 162 | region query makeQuery CAP_FACE | 00002598 |
| 157 | an imprint face that names several regions | 00008265 |
| 146 | an imprint edge named by the order of intersections | 00007485 |
| 113 | transform | 00004391 |
| 100 | extrude hasDraft true | 00009109 |
| 89 | extrude bodyType ToolBodyType.SURFACE | 00001048 |
| 77 | face disambiguation TDD | 00006543 |
| 72 | extrude second direction on the side of the first | 00030910 |
| 72 | region query makeQuery SWEPT_FACE | 00001625 |
| 47 | region query makeQuery SPLIT | 00004035 |
| 42 | edge query makeQuery SWEPT_EDGE | 00006068 |
| 37 | a region closed by the face of the sketch | 00022157 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 31 | an edge or a face named so | 00047226 |
| 7 | a face named so | 00007418 |
| 7 | a region | 00053336 |
| 4 | the plane of a sketch | 00262884 |
| 3 | an entity a sketch has | 00141366 |
| 2 | a body named so | 00007010 |
| 2 | cap edges that meet in one vertex | 00182030 |
| 2 | no point inside the region Sketch | 00740556 |
| 1 | ')' at | 00903030 |
| 1 | Extrude | 00081238 |
| 1 | a line named so | 00734220 |
| 1 | a single plane named so | 00715831 |
| 1 | no feature F | 00673209 |
| 1 | no feature FCSgfiYEbyqsPuG_ | 00834456 |
| 1 | no feature FXLR | 00544374 |

## FeatureFailed

| Parts | Reason | Example |
|---|---|---|
| 30 | Sweep Operation.Sweep.PathCorner | 00002526 |
| 22 | Fillet Operation.Blend.Unclosed | 00039647 |
| 17 | Fillet Operation.Blend.TooBig | 00039521 |
| 16 | Chamfer Operation.Blend.Unclosed | 00047613 |
| 15 | Fillet Operation.Blend.NoCap | 00029289 |
| 10 | Fillet Operation.Blend.NotManifold | 00053161 |
| 8 | Sweep Operation.Sweep.AxisNotInPlane | 00030209 |
| 6 | Extrude Operation.Boolean.NotManifold | 00189517 |
| 6 | Fillet Operation.Blend.Unsupported.RunOut | 00423471 |
| 6 | Fillet Operation.Blend.Unsupported.Support | 00088895 |
| 5 | Chamfer Operation.Blend.NotManifold | 00423125 |
| 4 | Chamfer Operation.Blend.Breakthrough | 00020712 |
| 4 | Chamfer Operation.Blend.NoCap | 00163369 |
| 4 | Fillet Operation.Blend.CannotExtend | 00541491 |
| 4 | Fillet Operation.Blend.Unsupported.Overflow | 00368717 |

## Bug

| Parts | Reason | Example |
|---|---|---|
| 2 | Fillet Internal.Check | 00126663 |
| 1 | Chamfer Internal.Check | 00324137 |
| 1 | Extrude Internal.Check | 00155660 |
| 1 | Extrude Internal.Unspecified | 00147095 |
| 1 | Fillet Internal.Unspecified | 00161552 |

## Invalid

| Parts | Reason | Example |
|---|---|---|
| 2 | Extrude | 00472686 |
| 1 | Sweep | 00856629 |

## ReferenceFailed

| Parts | Reason | Example |
|---|---|---|
| 362 | Nurbs( | 00000716 |
| 221 | Unsupported( | 00001406 |
| 71 | Malformed( | 00002691 |
| 2 | panic | 00028825 |
| 1 | Import(VertexOffCurve { edge | 00725119 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 142 | volume | 00026284 |
| 30 | 2 bodies (2 solids) instead of 1 solids | 00005667 |
| 20 | area | 00020283 |
| 13 | 1 bodies (1 solids) instead of 2 solids | 00025350 |
| 8 | 3 bodies (3 solids) instead of 1 solids | 00045178 |
| 7 | 5 bodies (5 solids) instead of 1 solids | 00013278 |
| 4 | 2 bodies (2 solids) instead of 3 solids | 00012830 |
| 3 | 5 bodies (5 solids) instead of 4 solids | 00253169 |
| 3 | 6 bodies (6 solids) instead of 1 solids | 00117399 |
| 3 | 7 bodies (7 solids) instead of 1 solids | 00384666 |
| 3 | centroid [- | 00240492 |
| 2 | 1 bodies (1 solids) instead of 3 solids | 00127481 |
| 2 | 2 bodies (2 solids) instead of 4 solids | 00640514 |
| 2 | 3 bodies (3 solids) instead of 2 solids | 00096676 |
| 2 | 3 bodies (3 solids) instead of 4 solids | 00637036 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00013409 | 44504 | ReferenceFailed |
| 00006379 | 37291 | Correct |
| 00229646 | 29355 | Unsupported |
| 00236456 | 25740 | Unsupported |
| 00236088 | 21348 | Correct |
| 00236383 | 21341 | Correct |
| 00007010 | 19191 | TranslationFailed |
| 00278282 | 15522 | Correct |
| 00236538 | 13480 | Correct |
| 00235476 | 10656 | ReferenceFailed |
| 00324137 | 10396 | Bug |
| 00940605 | 9514 | ReferenceFailed |
| 00237222 | 9105 | ReferenceFailed |
| 00589301 | 7762 | FeatureFailed |
| 00184895 | 7759 | Unsupported |
