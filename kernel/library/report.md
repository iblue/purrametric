# Library

10000 parts, 6375 supported.

| Outcome | Parts |
|---|---|
| Bug | 1 |
| Built | 162 |
| Correct | 5980 |
| FeatureFailed | 156 |
| Invalid | 1 |
| ReferenceFailed | 25 |
| TranslationFailed | 50 |
| Unsupported | 3625 |

Correct among the supported parts: 93.8 %.

## Regressions


0 regressions, 636 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 537 | skFitSpline | 00004129 |
| 308 | shell | 00000316 |
| 297 | skText | 00009907 |
| 292 | face query makeQuery IMPRINT | 00003810 |
| 187 | imprint of model geometry makeQuery IMPRINT | 00008596 |
| 156 | extrude surfaceEntities qUnion | 00002418 |
| 143 | an imprint face that names several regions | 00008265 |
| 133 | sweep | 00002526 |
| 131 | assignVariable | 00033645 |
| 131 | mirror | 00010326 |
| 129 | an imprint edge named by the order of intersections | 00007485 |
| 129 | region query makeQuery CAP_FACE | 00002598 |
| 93 | transform | 00004391 |
| 87 | extrude hasDraft true | 00009109 |
| 82 | extrude bodyType ToolBodyType.SURFACE | 00001048 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 26 | an edge or a face named so | 00047226 |
| 5 | a face named so | 00007418 |
| 5 | a region | 00074927 |
| 3 | the plane of a sketch | 00262884 |
| 2 | an entity a sketch has | 00141366 |
| 2 | no point inside the region Sketch | 00740556 |
| 1 | ')' at | 00903030 |
| 1 | a line named so | 00734220 |
| 1 | a single plane named so | 00715831 |
| 1 | cap edges that meet in one vertex | 00182030 |
| 1 | no feature F | 00673209 |
| 1 | no feature FCSgfiYEbyqsPuG_ | 00834456 |
| 1 | no feature FrM | 00212224 |

## FeatureFailed

| Parts | Reason | Example |
|---|---|---|
| 17 | Fillet Operation.Blend.Unclosed | 00039647 |
| 14 | Extrude Parameter.NotPlanarFace | 00014777 |
| 14 | Fillet Operation.Blend.NoCap | 00029289 |
| 12 | Fillet Operation.Blend.TooBig | 00039521 |
| 11 | Chamfer Operation.Blend.Unclosed | 00065848 |
| 7 | Fillet Operation.Blend.NotManifold | 00053161 |
| 6 | Fillet Operation.Blend.IntersectionFailed | 00086357 |
| 6 | Fillet Operation.Blend.Unsupported.Support | 00088895 |
| 5 | Chamfer Operation.Blend.NotManifold | 00423125 |
| 5 | Fillet Operation.Blend.CannotExtend | 00541491 |
| 5 | Loft Operation.Boolean.IntersectionFailed.NotConverged | 00184895 |
| 4 | Extrude Operation.Boolean.NotManifold | 00189517 |
| 4 | Extrude Operation.Boolean.Unresolved | 00007767 |
| 4 | Fillet Operation.Blend.Unsupported.Overflow | 00368717 |
| 4 | Fillet Operation.Blend.Unsupported.RunOut | 00423471 |

## Bug

| Parts | Reason | Example |
|---|---|---|
| 1 | Fillet Internal.Unspecified | 00161552 |

## Invalid

| Parts | Reason | Example |
|---|---|---|
| 1 | Extrude | 00872922 |

## ReferenceFailed

| Parts | Reason | Example |
|---|---|---|
| 12 | Nurbs( | 00112403 |
| 6 | Unsupported( | 00099831 |
| 2 | Import(OutOfTolerance { cell | 00673725 |
| 1 | Import(Fit { face | 00952274 |
| 1 | Import(Seam( | 00723529 |
| 1 | Import(VertexOffCurve { edge | 00330491 |
| 1 | a sliver of volume | 00008413 |
| 1 | invalid | 00734643 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 90 | volume | 00024747 |
| 27 | area | 00146218 |
| 14 | 1 bodies (1 solids) instead of 2 solids | 00067951 |
| 5 | 2 bodies (2 solids) instead of 1 solids | 00160388 |
| 3 | 1 bodies (1 solids) instead of 4 solids | 00405817 |
| 3 | 5 bodies (5 solids) instead of 4 solids | 00307354 |
| 2 | 1 bodies (1 solids) instead of 6 solids | 00364778 |
| 2 | 2 bodies (2 solids) instead of 3 solids | 00330760 |
| 1 | 1 bodies (1 solids) instead of 3 solids | 00618622 |
| 1 | 1 bodies (1 solids) instead of 5 solids | 00564680 |
| 1 | 1 bodies (1 solids) instead of 9 solids | 00803840 |
| 1 | 100 bodies (100 solids) instead of 61 solids | 00203957 |
| 1 | 13 bodies (13 solids) instead of 15 solids | 00371960 |
| 1 | 2 bodies (2 solids) instead of 16 solids | 00223807 |
| 1 | 3 bodies (3 solids) instead of 9 solids | 00496136 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00806958 | 22086 | Correct |
| 00945693 | 22007 | Correct |
| 00170374 | 18571 | Built |
| 00851599 | 17161 | Correct |
| 00822892 | 15160 | Correct |
| 00431181 | 11668 | Correct |
| 00759980 | 11058 | Correct |
| 00164463 | 11048 | Built |
| 00864097 | 10784 | Correct |
| 00646310 | 9815 | Correct |
| 00546993 | 8850 | Correct |
| 00940605 | 8703 | ReferenceFailed |
| 00175349 | 8116 | Correct |
| 00459992 | 8003 | Correct |
| 00442758 | 7932 | Correct |
