# Library

10000 parts, 6583 supported.

| Outcome | Parts |
|---|---|
| Bug | 6 |
| Built | 118 |
| Correct | 6193 |
| FeatureFailed | 184 |
| Invalid | 2 |
| ReferenceFailed | 26 |
| TranslationFailed | 54 |
| Unsupported | 3417 |

Correct among the supported parts: 94.1 %.

## Regressions

- 00360589: Fillet Operation.Blend.NoCap
- 00517316: Fillet Internal.Check
- 00573848: Fillet Operation.Blend.Unsupported.RunOut
- 00852609: 3 bodies (3 solids) instead of 2 solids

4 regressions, 208 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 542 | skFitSpline | 00004129 |
| 314 | shell | 00000316 |
| 299 | skText | 00009907 |
| 297 | face query makeQuery IMPRINT | 00003810 |
| 194 | imprint of model geometry makeQuery IMPRINT | 00008596 |
| 157 | extrude surfaceEntities qUnion | 00002418 |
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
| 28 | an edge or a face named so | 00047226 |
| 5 | a face named so | 00007418 |
| 5 | a region | 00074927 |
| 3 | the plane of a sketch | 00262884 |
| 2 | an entity a sketch has | 00141366 |
| 2 | no point inside the region Sketch | 00740556 |
| 1 | ')' at | 00903030 |
| 1 | Extrude | 00081238 |
| 1 | a line named so | 00734220 |
| 1 | a single plane named so | 00715831 |
| 1 | cap edges that meet in one vertex | 00182030 |
| 1 | no feature F | 00673209 |
| 1 | no feature FCSgfiYEbyqsPuG_ | 00834456 |
| 1 | no feature FXLR | 00544374 |
| 1 | no feature FrM | 00212224 |

## FeatureFailed

| Parts | Reason | Example |
|---|---|---|
| 27 | Sweep Operation.Sweep.PathCorner | 00002526 |
| 20 | Fillet Operation.Blend.Unclosed | 00039647 |
| 15 | Fillet Operation.Blend.NoCap | 00029289 |
| 14 | Fillet Operation.Blend.TooBig | 00039521 |
| 12 | Chamfer Operation.Blend.Unclosed | 00047613 |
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
| 14 | 1 bodies (1 solids) instead of 2 solids | 00067951 |
| 6 | area | 00165475 |
| 5 | 2 bodies (2 solids) instead of 1 solids | 00160388 |
| 3 | 1 bodies (1 solids) instead of 4 solids | 00405817 |
| 3 | 5 bodies (5 solids) instead of 4 solids | 00307354 |
| 2 | 1 bodies (1 solids) instead of 3 solids | 00190320 |
| 2 | 1 bodies (1 solids) instead of 6 solids | 00364778 |
| 2 | 2 bodies (2 solids) instead of 3 solids | 00330760 |
| 1 | 1 bodies (1 solids) instead of 5 solids | 00564680 |
| 1 | 1 bodies (1 solids) instead of 9 solids | 00803840 |
| 1 | 100 bodies (100 solids) instead of 61 solids | 00203957 |
| 1 | 13 bodies (13 solids) instead of 15 solids | 00371960 |
| 1 | 2 bodies (2 solids) instead of 14 solids | 00168221 |
| 1 | 2 bodies (2 solids) instead of 16 solids | 00223807 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00006379 | 31284 | Correct |
| 00170374 | 19524 | Correct |
| 00184895 | 12090 | Unsupported |
| 00452216 | 9715 | Correct |
| 00546993 | 9344 | Correct |
| 00164463 | 7862 | Correct |
| 00124464 | 7220 | Correct |
| 00229646 | 6858 | Unsupported |
| 00589301 | 6780 | FeatureFailed |
| 00940605 | 6625 | ReferenceFailed |
| 00431181 | 6190 | Correct |
| 00283098 | 5005 | FeatureFailed |
| 00009641 | 4657 | Correct |
| 00398403 | 4058 | Correct |
| 00018584 | 3702 | Correct |
