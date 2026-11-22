# Library

10000 parts, 7189 supported.

| Outcome | Parts |
|---|---|
| Bug | 5 |
| Built | 174 |
| Correct | 6693 |
| FeatureFailed | 215 |
| Invalid | 3 |
| ReferenceFailed | 29 |
| Timeout | 1 |
| TranslationFailed | 69 |
| Unsupported | 2811 |

Correct among the supported parts: 93.1 %.

## Regressions


0 regressions, 284 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 562 | skFitSpline | 00004129 |
| 331 | shell | 00000316 |
| 324 | skText | 00009907 |
| 162 | region query makeQuery CAP_FACE | 00002598 |
| 158 | an imprint face that names several regions | 00008265 |
| 146 | an imprint edge named by the order of intersections | 00007485 |
| 113 | transform | 00004391 |
| 100 | extrude hasDraft true | 00009109 |
| 89 | extrude bodyType ToolBodyType.SURFACE | 00001048 |
| 77 | face disambiguation TDD | 00006543 |
| 72 | extrude second direction on the side of the first | 00030910 |
| 72 | region query makeQuery SWEPT_FACE | 00001625 |
| 53 | a region closed by the face of the sketch | 00007010 |
| 47 | region query makeQuery SPLIT | 00004035 |
| 42 | edge query makeQuery SWEPT_EDGE | 00006068 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 33 | an edge or a face named so | 00047226 |
| 7 | a face named so | 00007418 |
| 7 | a region | 00053336 |
| 4 | the plane of a sketch | 00262884 |
| 3 | an entity a sketch has | 00141366 |
| 2 | cap edges that meet in one vertex | 00182030 |
| 2 | no point inside the region Sketch | 00740556 |
| 1 | ')' at | 00903030 |
| 1 | Extrude | 00081238 |
| 1 | a body named so | 00942501 |
| 1 | a line named so | 00734220 |
| 1 | a single plane named so | 00715831 |
| 1 | no feature F | 00673209 |
| 1 | no feature FCSgfiYEbyqsPuG_ | 00834456 |
| 1 | no feature FXLR | 00544374 |

## FeatureFailed

| Parts | Reason | Example |
|---|---|---|
| 30 | Sweep Operation.Sweep.PathCorner | 00002526 |
| 23 | Fillet Operation.Blend.Unclosed | 00039647 |
| 17 | Fillet Operation.Blend.TooBig | 00039521 |
| 16 | Fillet Operation.Blend.NoCap | 00029289 |
| 15 | Chamfer Operation.Blend.Unclosed | 00047613 |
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
| 1 | Chamfer Internal.Check | 00324137 |
| 1 | Extrude Internal.Check | 00155660 |
| 1 | Extrude Internal.Unspecified | 00147095 |
| 1 | Fillet Internal.Check | 00517316 |
| 1 | Fillet Internal.Unspecified | 00161552 |

## Invalid

| Parts | Reason | Example |
|---|---|---|
| 2 | Extrude | 00472686 |
| 1 | Sweep | 00856629 |

## ReferenceFailed

| Parts | Reason | Example |
|---|---|---|
| 15 | Nurbs( | 00112403 |
| 8 | Unsupported( | 00007767 |
| 2 | Import(OutOfTolerance { cell | 00673725 |
| 1 | Import(Seam( | 00723529 |
| 1 | Import(VertexOffCurve { edge | 00330491 |
| 1 | a sliver of volume | 00008413 |
| 1 | invalid | 00734643 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 83 | volume | 00024747 |
| 21 | 2 bodies (2 solids) instead of 1 solids | 00078364 |
| 16 | 1 bodies (1 solids) instead of 2 solids | 00067951 |
| 9 | area | 00165475 |
| 5 | 2 bodies (2 solids) instead of 3 solids | 00012986 |
| 4 | 3 bodies (3 solids) instead of 2 solids | 00096676 |
| 3 | 1 bodies (1 solids) instead of 3 solids | 00076476 |
| 3 | 1 bodies (1 solids) instead of 4 solids | 00405817 |
| 3 | 1 bodies (1 solids) instead of 6 solids | 00364778 |
| 3 | 5 bodies (5 solids) instead of 4 solids | 00307354 |
| 1 | 1 bodies (1 solids) instead of 5 solids | 00564680 |
| 1 | 1 bodies (1 solids) instead of 9 solids | 00803840 |
| 1 | 100 bodies (100 solids) instead of 61 solids | 00203957 |
| 1 | 12 bodies (12 solids) instead of 14 solids | 00237696 |
| 1 | 13 bodies (13 solids) instead of 15 solids | 00371960 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00155660 | 118783 | Bug |
| 00006379 | 16359 | Correct |
| 00940605 | 13807 | ReferenceFailed |
| 00452216 | 9875 | Correct |
| 00297916 | 9872 | Correct |
| 00472686 | 9186 | Invalid |
| 00431181 | 8772 | Correct |
| 00147095 | 8220 | Bug |
| 00324137 | 8142 | Bug |
| 00170374 | 7383 | Correct |
| 00283098 | 7284 | FeatureFailed |
| 00398403 | 7155 | Correct |
| 00928241 | 6971 | FeatureFailed |
| 00945693 | 6931 | Correct |
| 00184895 | 6808 | Unsupported |
