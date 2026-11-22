# Library

10000 parts, 7543 supported.

| Outcome | Parts |
|---|---|
| Bug | 7 |
| Built | 252 |
| Correct | 6884 |
| FeatureFailed | 241 |
| Invalid | 3 |
| ReferenceFailed | 65 |
| TranslationFailed | 91 |
| Unsupported | 2457 |

Correct among the supported parts: 91.3 %.

## Regressions


0 regressions, 2 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 565 | skFitSpline | 00004129 |
| 344 | shell | 00000316 |
| 332 | skText | 00009907 |
| 163 | an imprint face that names several regions | 00008265 |
| 146 | an imprint edge named by the order of intersections | 00007485 |
| 118 | transform | 00004391 |
| 101 | extrude hasDraft true | 00009109 |
| 91 | face disambiguation TDD | 00006543 |
| 75 | extrude second direction on the side of the first | 00008944 |
| 55 | a region closed by the face of the sketch | 00007010 |
| 42 | edge query makeQuery SWEPT_EDGE | 00006068 |
| 36 | imprint of model geometry makeQuery IMPRINT | 00002289 |
| 34 | skEllipticalArc | 00031269 |
| 27 | loft face section | 00016167 |
| 25 | fillet crossSection FilletCrossSection.CONIC | 00023477 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 43 | an edge or a face named so | 00012562 |
| 13 | a face named so | 00007418 |
| 8 | a region | 00053336 |
| 4 | the plane of a sketch | 00262884 |
| 3 | an entity a sketch has | 00141366 |
| 2 | a body named so | 00369829 |
| 2 | cap edges that meet in one vertex | 00182030 |
| 2 | no feature F | 00502478 |
| 2 | no point inside the region Sketch | 00740556 |
| 1 | ')' at | 00903030 |
| 1 | Extrude | 00081238 |
| 1 | a line named so | 00734220 |
| 1 | a single plane named so | 00715831 |
| 1 | a sketch with curves | 00291471 |
| 1 | no feature FCSgfiYEbyqsPuG_ | 00834456 |

## FeatureFailed

| Parts | Reason | Example |
|---|---|---|
| 31 | Sweep Operation.Sweep.PathCorner | 00002526 |
| 23 | Fillet Operation.Blend.Unclosed | 00039647 |
| 18 | Fillet Operation.Blend.TooBig | 00039521 |
| 16 | Chamfer Operation.Blend.Unclosed | 00047613 |
| 16 | Fillet Operation.Blend.NoCap | 00029289 |
| 11 | Fillet Operation.Blend.NotManifold | 00053161 |
| 9 | Fillet Operation.Blend.Unsupported.Support | 00088895 |
| 8 | Extrude Operation.Boolean.NotManifold | 00189517 |
| 8 | Sweep Operation.Sweep.AxisNotInPlane | 00030209 |
| 6 | Fillet Operation.Blend.Unsupported.Overflow | 00368717 |
| 6 | Fillet Operation.Blend.Unsupported.RunOut | 00423471 |
| 5 | Chamfer Operation.Blend.NoCap | 00055954 |
| 5 | Chamfer Operation.Blend.NotManifold | 00423125 |
| 5 | Extrude Parameter.EndPlaneNotAhead | 00056282 |
| 5 | Revolve Operation.Sweep.AxisNotInPlane | 00140218 |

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
| 96 | volume | 00024747 |
| 27 | 2 bodies (1 solids) instead of 1 solids | 00036121 |
| 26 | 2 bodies (2 solids) instead of 1 solids | 00078364 |
| 16 | 1 bodies (1 solids) instead of 2 solids | 00067951 |
| 9 | area | 00165475 |
| 5 | 2 bodies (2 solids) instead of 3 solids | 00012986 |
| 5 | 3 bodies (3 solids) instead of 2 solids | 00096676 |
| 4 | 3 bodies (2 solids) instead of 2 solids | 00047922 |
| 4 | 5 bodies (5 solids) instead of 4 solids | 00307354 |
| 3 | 1 bodies (1 solids) instead of 3 solids | 00076476 |
| 3 | 1 bodies (1 solids) instead of 4 solids | 00405817 |
| 3 | 1 bodies (1 solids) instead of 6 solids | 00364778 |
| 3 | 3 bodies (1 solids) instead of 1 solids | 00212927 |
| 3 | 4 bodies (1 solids) instead of 1 solids | 00193831 |
| 3 | 5 bodies (1 solids) instead of 1 solids | 00099635 |

## Slowest parts

| Part | Time (ms) | Outcome |
|---|---|---|
| 00940605 | 22681 | ReferenceFailed |
| 00006379 | 17858 | Correct |
| 00170374 | 12206 | Correct |
| 00546993 | 11938 | Correct |
| 00184895 | 7996 | Unsupported |
| 00532406 | 7513 | Built |
| 00768931 | 7261 | Built |
| 00983168 | 6519 | Unsupported |
| 00945693 | 6444 | Correct |
| 00297916 | 5998 | Correct |
| 00898553 | 5864 | Correct |
| 00928241 | 5846 | FeatureFailed |
| 00164463 | 5527 | Correct |
| 00589301 | 5402 | FeatureFailed |
| 00452216 | 5294 | Correct |
