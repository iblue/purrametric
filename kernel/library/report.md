# Library

10000 parts, 7773 supported.

| Outcome | Parts |
|---|---|
| Bug | 9 |
| Built | 309 |
| Correct | 7018 |
| FeatureFailed | 261 |
| Invalid | 3 |
| ReferenceFailed | 65 |
| TranslationFailed | 108 |
| Unsupported | 2227 |

Correct among the supported parts: 90.3 %.

## Regressions


0 regressions, 122 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 569 | skFitSpline | 00004129 |
| 347 | shell | 00000316 |
| 336 | skText | 00009907 |
| 167 | an imprint edge named by the order of intersections | 00007485 |
| 101 | extrude hasDraft true | 00009109 |
| 80 | extrude second direction on the side of the first | 00008944 |
| 63 | a region closed by the face of the sketch | 00007010 |
| 46 | edges a true dependency tells apart | 00009508 |
| 44 | edge query makeQuery SWEPT_EDGE | 00006068 |
| 38 | imprint of model geometry makeQuery IMPRINT | 00002289 |
| 34 | skEllipticalArc | 00031269 |
| 27 | loft face section | 00016167 |
| 26 | fillet crossSection FilletCrossSection.CONIC | 00023477 |
| 23 | faces a true dependency tells apart | 00006543 |
| 21 | an imprint edge named by the order of many intersections | 00001973 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 50 | an edge or a face named so | 00012562 |
| 21 | a face named so | 00007418 |
| 8 | a region | 00053336 |
| 4 | an entity a sketch has | 00141366 |
| 4 | the plane of a sketch | 00262884 |
| 3 | a body named so | 00369829 |
| 2 | a line named so | 00035758 |
| 2 | cap edges that meet in one vertex | 00182030 |
| 2 | no feature F | 00502478 |
| 1 | ')' at | 00903030 |
| 1 | Extrude | 00081238 |
| 1 | a single plane named so | 00715831 |
| 1 | a sketch with curves | 00291471 |
| 1 | no feature FCSgfiYEbyqsPuG_ | 00834456 |
| 1 | no feature FXLR | 00544374 |

## FeatureFailed

| Parts | Reason | Example |
|---|---|---|
| 31 | Sweep Operation.Sweep.PathCorner | 00002526 |
| 25 | Fillet Operation.Blend.Unclosed | 00039647 |
| 19 | Fillet Operation.Blend.TooBig | 00039521 |
| 17 | Chamfer Operation.Blend.Unclosed | 00047613 |
| 17 | Fillet Operation.Blend.NoCap | 00029289 |
| 13 | Fillet Operation.Blend.NotManifold | 00053161 |
| 9 | Extrude Operation.Boolean.NotManifold | 00189517 |
| 9 | Fillet Operation.Blend.Unsupported.Support | 00088895 |
| 9 | Sweep Operation.Sweep.AxisNotInPlane | 00030209 |
| 7 | Extrude Parameter.EndPlaneNotAhead | 00056282 |
| 7 | Fillet Operation.Blend.Unsupported.RunOut | 00237449 |
| 6 | Chamfer Operation.Blend.NotManifold | 00423125 |
| 6 | Fillet Operation.Blend.Unsupported.Overflow | 00368717 |
| 5 | Chamfer Operation.Blend.NoCap | 00055954 |
| 5 | Revolve Operation.Sweep.AxisNotInPlane | 00140218 |

## Bug

| Parts | Reason | Example |
|---|---|---|
| 3 | Fillet Internal.Unspecified | 00161552 |
| 2 | Fillet Internal.Check | 00126663 |
| 1 | Chamfer Internal.Check | 00324137 |
| 1 | Extrude Internal.Check | 00155660 |
| 1 | Extrude Internal.Inconsistent | 00773002 |
| 1 | Extrude Internal.Unspecified | 00147095 |

## Invalid

| Parts | Reason | Example |
|---|---|---|
| 2 | Extrude | 00472686 |
| 1 | Sweep | 00856629 |

## ReferenceFailed

| Parts | Reason | Example |
|---|---|---|
| 33 | NoSolid | 00090218 |
| 16 | Nurbs( | 00112403 |
| 9 | Unsupported( | 00007767 |
| 2 | Import(OutOfTolerance { cell | 00673725 |
| 2 | Import(VertexOffCurve { edge | 00330491 |
| 1 | Import(Seam( | 00723529 |
| 1 | a sliver of volume | 00008413 |
| 1 | invalid | 00734643 |

## Built

| Parts | Reason | Example |
|---|---|---|
| 120 | volume | 00008265 |
| 29 | 2 bodies (2 solids) instead of 1 solids | 00042600 |
| 27 | 2 bodies (1 solids) instead of 1 solids | 00036121 |
| 26 | 1 bodies (1 solids) instead of 2 solids | 00067951 |
| 10 | area | 00165475 |
| 7 | 2 bodies (2 solids) instead of 3 solids | 00012986 |
| 7 | 3 bodies (3 solids) instead of 2 solids | 00023309 |
| 6 | 1 bodies (1 solids) instead of 3 solids | 00076476 |
| 5 | 5 bodies (5 solids) instead of 4 solids | 00044002 |
| 4 | 3 bodies (2 solids) instead of 2 solids | 00047922 |
| 3 | 1 bodies (1 solids) instead of 4 solids | 00405817 |
| 3 | 1 bodies (1 solids) instead of 6 solids | 00364778 |
| 3 | 3 bodies (1 solids) instead of 1 solids | 00212927 |
| 3 | 3 bodies (3 solids) instead of 1 solids | 00005221 |
| 3 | 4 bodies (1 solids) instead of 1 solids | 00193831 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00320200 | 115835 | FeatureFailed |
| 00006379 | 45093 | Correct |
| 00170374 | 24623 | Correct |
| 00297916 | 17485 | Correct |
| 00452216 | 16288 | Correct |
| 00184895 | 14526 | Unsupported |
| 00322380 | 12008 | Correct |
| 00164463 | 10242 | Correct |
| 00229646 | 8013 | Unsupported |
| 00124464 | 7636 | Correct |
| 00283098 | 7360 | FeatureFailed |
| 00546993 | 6836 | Correct |
| 00009641 | 6770 | Correct |
| 00458366 | 6766 | Built |
| 00940605 | 6632 | ReferenceFailed |
