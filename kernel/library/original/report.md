# Library

10000 parts, 6589 supported.

| Outcome | Parts |
|---|---|
| Bug | 6 |
| Built | 179 |
| Correct | 5613 |
| FeatureFailed | 181 |
| Invalid | 2 |
| ReferenceFailed | 554 |
| TranslationFailed | 54 |
| Unsupported | 3411 |

Correct among the supported parts: 85.2 %.

## Regressions

- 00517316: Fillet Internal.Check

1 regressions, 192 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 542 | skFitSpline | 00004129 |
| 315 | shell | 00000316 |
| 299 | skText | 00009907 |
| 297 | face query makeQuery IMPRINT | 00003810 |
| 194 | imprint of model geometry makeQuery IMPRINT | 00008596 |
| 158 | extrude surfaceEntities qUnion | 00002418 |
| 145 | an imprint face that names several regions | 00008265 |
| 137 | region query makeQuery CAP_FACE | 00002598 |
| 131 | assignVariable | 00033645 |
| 129 | an imprint edge named by the order of intersections | 00007485 |
| 100 | transform | 00004391 |
| 88 | extrude hasDraft true | 00009109 |
| 83 | extrude bodyType ToolBodyType.SURFACE | 00001048 |
| 82 | mirror operationType NewBodyOperationType.ADD | 00010883 |
| 69 | face disambiguation TDD | 00006543 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 27 | an edge or a face named so | 00047226 |
| 5 | a face named so | 00007418 |
| 5 | a region | 00074927 |
| 3 | the plane of a sketch | 00262884 |
| 2 | an entity a sketch has | 00141366 |
| 2 | no point inside the region Sketch | 00740556 |
| 1 | ')' at | 00903030 |
| 1 | Extrude | 00081238 |
| 1 | a body named so | 00007010 |
| 1 | a line named so | 00734220 |
| 1 | a single plane named so | 00715831 |
| 1 | cap edges that meet in one vertex | 00182030 |
| 1 | no feature F | 00673209 |
| 1 | no feature FCSgfiYEbyqsPuG_ | 00834456 |
| 1 | no feature FXLR | 00544374 |

## FeatureFailed

| Parts | Reason | Example |
|---|---|---|
| 27 | Sweep Operation.Sweep.PathCorner | 00002526 |
| 18 | Fillet Operation.Blend.Unclosed | 00039647 |
| 14 | Fillet Operation.Blend.NoCap | 00029289 |
| 14 | Fillet Operation.Blend.TooBig | 00039521 |
| 13 | Chamfer Operation.Blend.Unclosed | 00047613 |
| 9 | Fillet Operation.Blend.NotManifold | 00053161 |
| 7 | Sweep Operation.Sweep.AxisNotInPlane | 00030209 |
| 6 | Fillet Operation.Blend.Unsupported.RunOut | 00423471 |
| 6 | Fillet Operation.Blend.Unsupported.Support | 00088895 |
| 5 | Chamfer Operation.Blend.NotManifold | 00423125 |
| 5 | Extrude Operation.Boolean.NotManifold | 00189517 |
| 4 | Chamfer Operation.Blend.NoCap | 00163369 |
| 4 | Fillet Operation.Blend.CannotExtend | 00541491 |
| 4 | Fillet Operation.Blend.Unsupported.Overflow | 00368717 |
| 3 | Fillet Operation.Blend.Breakthrough | 00225097 |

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
| 1 | Extrude | 00872922 |
| 1 | Sweep | 00856629 |

## ReferenceFailed

| Parts | Reason | Example |
|---|---|---|
| 302 | Nurbs( | 00000716 |
| 184 | Unsupported( | 00001406 |
| 65 | Malformed( | 00002691 |
| 2 | panic | 00028825 |
| 1 | Import(VertexOffCurve { edge | 00725119 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 98 | volume | 00026284 |
| 15 | 2 bodies (2 solids) instead of 1 solids | 00005667 |
| 15 | area | 00244638 |
| 6 | 1 bodies (1 solids) instead of 2 solids | 00042098 |
| 6 | 3 bodies (3 solids) instead of 1 solids | 00057438 |
| 6 | 5 bodies (5 solids) instead of 1 solids | 00013278 |
| 3 | 6 bodies (6 solids) instead of 1 solids | 00117399 |
| 3 | 7 bodies (7 solids) instead of 1 solids | 00384666 |
| 2 | 1 bodies (1 solids) instead of 3 solids | 00127481 |
| 2 | 2 bodies (2 solids) instead of 3 solids | 00012830 |
| 2 | 2 bodies (2 solids) instead of 4 solids | 00640514 |
| 2 | 5 bodies (5 solids) instead of 4 solids | 00253169 |
| 2 | centroid [- | 00240492 |
| 1 | 10 bodies (10 solids) instead of 7 solids | 00010595 |
| 1 | 100 bodies (100 solids) instead of 1 solids | 00203957 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00013409 | 27598 | Unsupported |
| 00006379 | 26217 | Correct |
| 00007010 | 11318 | TranslationFailed |
| 00184895 | 10205 | Unsupported |
| 00452216 | 8795 | ReferenceFailed |
| 00546993 | 8599 | Correct |
| 00518456 | 6788 | Correct |
| 00940605 | 6520 | ReferenceFailed |
| 00589301 | 6362 | FeatureFailed |
| 00229646 | 6033 | Unsupported |
| 00124464 | 5355 | ReferenceFailed |
| 00283098 | 4160 | FeatureFailed |
| 00600312 | 3360 | Correct |
| 00398403 | 3332 | Correct |
| 00406808 | 3240 | ReferenceFailed |
