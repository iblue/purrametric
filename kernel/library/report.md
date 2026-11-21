# Library

10000 parts, 6665 supported.

| Outcome | Parts |
|---|---|
| Bug | 6 |
| Built | 136 |
| Correct | 6242 |
| FeatureFailed | 194 |
| Invalid | 2 |
| ReferenceFailed | 26 |
| TranslationFailed | 59 |
| Unsupported | 3335 |

Correct among the supported parts: 93.7 %.

## Regressions


0 regressions, 49 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 542 | skFitSpline | 00004129 |
| 317 | shell | 00000316 |
| 299 | face query makeQuery IMPRINT | 00003810 |
| 299 | skText | 00009907 |
| 196 | imprint of model geometry makeQuery IMPRINT | 00008596 |
| 158 | extrude surfaceEntities qUnion | 00002418 |
| 145 | an imprint face that names several regions | 00008265 |
| 137 | region query makeQuery CAP_FACE | 00002598 |
| 131 | assignVariable | 00033645 |
| 130 | an imprint edge named by the order of intersections | 00007485 |
| 101 | transform | 00004391 |
| 89 | extrude hasDraft true | 00009109 |
| 83 | extrude bodyType ToolBodyType.SURFACE | 00001048 |
| 70 | face disambiguation TDD | 00006543 |
| 67 | region query makeQuery SWEPT_FACE | 00001625 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 31 | an edge or a face named so | 00047226 |
| 5 | a face named so | 00007418 |
| 5 | a region | 00074927 |
| 3 | an entity a sketch has | 00141366 |
| 3 | the plane of a sketch | 00262884 |
| 2 | no point inside the region Sketch | 00740556 |
| 1 | ')' at | 00903030 |
| 1 | Extrude | 00081238 |
| 1 | a line named so | 00734220 |
| 1 | a single plane named so | 00715831 |
| 1 | cap edges that meet in one vertex | 00182030 |
| 1 | no feature F | 00673209 |
| 1 | no feature FCSgfiYEbyqsPuG_ | 00834456 |
| 1 | no feature FXLR | 00544374 |
| 1 | no feature Ffi | 00433194 |

## FeatureFailed

| Parts | Reason | Example |
|---|---|---|
| 28 | Sweep Operation.Sweep.PathCorner | 00002526 |
| 21 | Fillet Operation.Blend.Unclosed | 00039647 |
| 16 | Fillet Operation.Blend.TooBig | 00039521 |
| 15 | Fillet Operation.Blend.NoCap | 00029289 |
| 12 | Chamfer Operation.Blend.Unclosed | 00047613 |
| 10 | Fillet Operation.Blend.NotManifold | 00053161 |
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
| 12 | Nurbs( | 00112403 |
| 8 | Unsupported( | 00007767 |
| 2 | Import(OutOfTolerance { cell | 00673725 |
| 1 | Import(Seam( | 00723529 |
| 1 | Import(VertexOffCurve { edge | 00330491 |
| 1 | a sliver of volume | 00008413 |
| 1 | invalid | 00734643 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 62 | volume | 00024747 |
| 17 | 2 bodies (2 solids) instead of 1 solids | 00078364 |
| 14 | 1 bodies (1 solids) instead of 2 solids | 00067951 |
| 6 | area | 00165475 |
| 4 | 2 bodies (2 solids) instead of 3 solids | 00330760 |
| 3 | 1 bodies (1 solids) instead of 3 solids | 00076476 |
| 3 | 1 bodies (1 solids) instead of 4 solids | 00405817 |
| 3 | 5 bodies (5 solids) instead of 4 solids | 00307354 |
| 2 | 1 bodies (1 solids) instead of 6 solids | 00364778 |
| 2 | 3 bodies (3 solids) instead of 2 solids | 00315231 |
| 1 | 1 bodies (1 solids) instead of 5 solids | 00564680 |
| 1 | 1 bodies (1 solids) instead of 9 solids | 00803840 |
| 1 | 100 bodies (100 solids) instead of 61 solids | 00203957 |
| 1 | 13 bodies (13 solids) instead of 15 solids | 00371960 |
| 1 | 2 bodies (2 solids) instead of 14 solids | 00168221 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00006379 | 28085 | Correct |
| 00170374 | 18428 | Correct |
| 00184895 | 11155 | Unsupported |
| 00452216 | 9664 | Correct |
| 00546993 | 9200 | Correct |
| 00229646 | 8364 | Unsupported |
| 00164463 | 7188 | Correct |
| 00940605 | 6989 | ReferenceFailed |
| 00124464 | 6632 | Correct |
| 00589301 | 6525 | FeatureFailed |
| 00431181 | 5839 | Correct |
| 00009641 | 5053 | Correct |
| 00283098 | 4423 | FeatureFailed |
| 00018584 | 3979 | Correct |
| 00678799 | 3705 | Correct |
