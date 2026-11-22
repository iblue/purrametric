# Library

10000 parts, 6865 supported.

| Outcome | Parts |
|---|---|
| Bug | 6 |
| Built | 229 |
| Correct | 5774 |
| FeatureFailed | 200 |
| Invalid | 2 |
| ReferenceFailed | 593 |
| TranslationFailed | 61 |
| Unsupported | 3135 |

Correct among the supported parts: 84.1 %.

## Regressions


0 regressions, 118 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 554 | skFitSpline | 00004129 |
| 327 | shell | 00000316 |
| 305 | face query makeQuery IMPRINT | 00003810 |
| 303 | skText | 00009907 |
| 201 | imprint of model geometry makeQuery IMPRINT | 00008596 |
| 148 | an imprint face that names several regions | 00008265 |
| 143 | region query makeQuery CAP_FACE | 00002598 |
| 137 | an imprint edge named by the order of intersections | 00007485 |
| 107 | transform | 00004391 |
| 96 | extrude hasDraft true | 00009109 |
| 85 | extrude bodyType ToolBodyType.SURFACE | 00001048 |
| 74 | face disambiguation TDD | 00006543 |
| 68 | region query makeQuery SWEPT_FACE | 00001625 |
| 66 | extrude second direction on the side of the first | 00030910 |
| 43 | region query makeQuery SPLIT | 00004035 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 30 | an edge or a face named so | 00047226 |
| 5 | a face named so | 00007418 |
| 5 | a region | 00074927 |
| 4 | the plane of a sketch | 00262884 |
| 3 | an entity a sketch has | 00141366 |
| 2 | cap edges that meet in one vertex | 00182030 |
| 2 | no point inside the region Sketch | 00740556 |
| 1 | ')' at | 00903030 |
| 1 | Extrude | 00081238 |
| 1 | a body named so | 00007010 |
| 1 | a line named so | 00734220 |
| 1 | a single plane named so | 00715831 |
| 1 | no feature F | 00673209 |
| 1 | no feature FCSgfiYEbyqsPuG_ | 00834456 |
| 1 | no feature FXLR | 00544374 |

## FeatureFailed

| Parts | Reason | Example |
|---|---|---|
| 30 | Sweep Operation.Sweep.PathCorner | 00002526 |
| 21 | Fillet Operation.Blend.Unclosed | 00039647 |
| 16 | Fillet Operation.Blend.TooBig | 00039521 |
| 15 | Fillet Operation.Blend.NoCap | 00029289 |
| 14 | Chamfer Operation.Blend.Unclosed | 00047613 |
| 10 | Fillet Operation.Blend.NotManifold | 00053161 |
| 7 | Sweep Operation.Sweep.AxisNotInPlane | 00030209 |
| 6 | Fillet Operation.Blend.Unsupported.RunOut | 00423471 |
| 6 | Fillet Operation.Blend.Unsupported.Support | 00088895 |
| 5 | Chamfer Operation.Blend.NotManifold | 00423125 |
| 5 | Extrude Operation.Boolean.NotManifold | 00189517 |
| 4 | Chamfer Operation.Blend.NoCap | 00163369 |
| 4 | Fillet Operation.Blend.CannotExtend | 00541491 |
| 4 | Fillet Operation.Blend.Unsupported.Overflow | 00368717 |
| 4 | Sweep Parameter.PathFromDifferentSketches | 00036215 |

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
| 319 | Nurbs( | 00000716 |
| 202 | Unsupported( | 00001406 |
| 69 | Malformed( | 00002691 |
| 2 | panic | 00028825 |
| 1 | Import(VertexOffCurve { edge | 00725119 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 119 | volume | 00026284 |
| 27 | 2 bodies (2 solids) instead of 1 solids | 00005667 |
| 18 | area | 00020283 |
| 8 | 1 bodies (1 solids) instead of 2 solids | 00042098 |
| 8 | 3 bodies (3 solids) instead of 1 solids | 00045178 |
| 6 | 5 bodies (5 solids) instead of 1 solids | 00013278 |
| 4 | 2 bodies (2 solids) instead of 3 solids | 00012830 |
| 3 | 5 bodies (5 solids) instead of 4 solids | 00253169 |
| 3 | 6 bodies (6 solids) instead of 1 solids | 00117399 |
| 3 | 7 bodies (7 solids) instead of 1 solids | 00384666 |
| 3 | centroid [- | 00240492 |
| 2 | 1 bodies (1 solids) instead of 3 solids | 00127481 |
| 2 | 2 bodies (2 solids) instead of 4 solids | 00640514 |
| 2 | 3 bodies (3 solids) instead of 4 solids | 00637036 |
| 2 | 4 bodies (4 solids) instead of 1 solids | 00066361 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00013409 | 47632 | Unsupported |
| 00006379 | 36484 | Correct |
| 00007010 | 17538 | TranslationFailed |
| 00546993 | 12558 | Correct |
| 00452216 | 11329 | ReferenceFailed |
| 00184895 | 10996 | Unsupported |
| 00940605 | 10071 | ReferenceFailed |
| 00518456 | 9498 | Correct |
| 00229646 | 8949 | Unsupported |
| 00589301 | 8355 | FeatureFailed |
| 00124464 | 7569 | ReferenceFailed |
| 00678799 | 4827 | Correct |
| 00532406 | 4781 | Built |
| 00600312 | 4781 | Correct |
| 00283098 | 4288 | FeatureFailed |
