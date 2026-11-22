# Library

10000 parts, 6859 supported.

| Outcome | Parts |
|---|---|
| Bug | 6 |
| Built | 149 |
| Correct | 6409 |
| FeatureFailed | 203 |
| Invalid | 2 |
| ReferenceFailed | 28 |
| TranslationFailed | 62 |
| Unsupported | 3141 |

Correct among the supported parts: 93.4 %.

## Regressions


0 regressions, 167 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 554 | skFitSpline | 00004129 |
| 326 | shell | 00000316 |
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
| 32 | an edge or a face named so | 00047226 |
| 5 | a face named so | 00007418 |
| 5 | a region | 00074927 |
| 4 | the plane of a sketch | 00262884 |
| 3 | an entity a sketch has | 00141366 |
| 2 | cap edges that meet in one vertex | 00182030 |
| 2 | no point inside the region Sketch | 00740556 |
| 1 | ')' at | 00903030 |
| 1 | Extrude | 00081238 |
| 1 | a line named so | 00734220 |
| 1 | a single plane named so | 00715831 |
| 1 | no feature F | 00673209 |
| 1 | no feature FCSgfiYEbyqsPuG_ | 00834456 |
| 1 | no feature FXLR | 00544374 |
| 1 | no feature Ffi | 00433194 |

## FeatureFailed

| Parts | Reason | Example |
|---|---|---|
| 30 | Sweep Operation.Sweep.PathCorner | 00002526 |
| 22 | Fillet Operation.Blend.Unclosed | 00039647 |
| 16 | Fillet Operation.Blend.NoCap | 00029289 |
| 16 | Fillet Operation.Blend.TooBig | 00039521 |
| 13 | Chamfer Operation.Blend.Unclosed | 00047613 |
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
| 14 | Nurbs( | 00112403 |
| 8 | Unsupported( | 00007767 |
| 2 | Import(OutOfTolerance { cell | 00673725 |
| 1 | Import(Seam( | 00723529 |
| 1 | Import(VertexOffCurve { edge | 00330491 |
| 1 | a sliver of volume | 00008413 |
| 1 | invalid | 00734643 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 65 | volume | 00024747 |
| 20 | 2 bodies (2 solids) instead of 1 solids | 00078364 |
| 15 | 1 bodies (1 solids) instead of 2 solids | 00067951 |
| 8 | area | 00165475 |
| 5 | 2 bodies (2 solids) instead of 3 solids | 00012986 |
| 3 | 1 bodies (1 solids) instead of 3 solids | 00076476 |
| 3 | 1 bodies (1 solids) instead of 4 solids | 00405817 |
| 3 | 1 bodies (1 solids) instead of 6 solids | 00364778 |
| 3 | 3 bodies (3 solids) instead of 2 solids | 00315231 |
| 3 | 5 bodies (5 solids) instead of 4 solids | 00307354 |
| 1 | 1 bodies (1 solids) instead of 5 solids | 00564680 |
| 1 | 1 bodies (1 solids) instead of 9 solids | 00803840 |
| 1 | 100 bodies (100 solids) instead of 61 solids | 00203957 |
| 1 | 12 bodies (12 solids) instead of 14 solids | 00237696 |
| 1 | 13 bodies (13 solids) instead of 15 solids | 00371960 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00006379 | 31854 | Correct |
| 00170374 | 18138 | Correct |
| 00184895 | 11793 | Unsupported |
| 00546993 | 11711 | Correct |
| 00452216 | 11535 | Correct |
| 00589301 | 9410 | FeatureFailed |
| 00940605 | 7820 | ReferenceFailed |
| 00164463 | 7812 | Correct |
| 00124464 | 7065 | Correct |
| 00229646 | 6905 | Unsupported |
| 00532406 | 6576 | Built |
| 00431181 | 6204 | Correct |
| 00009641 | 4996 | Correct |
| 00283098 | 4594 | FeatureFailed |
| 00678799 | 4522 | Correct |
