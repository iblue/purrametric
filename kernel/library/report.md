# Library

10000 parts, 7566 supported.

| Outcome | Parts |
|---|---|
| Bug | 7 |
| Built | 254 |
| Correct | 6896 |
| FeatureFailed | 246 |
| Invalid | 3 |
| ReferenceFailed | 65 |
| TranslationFailed | 95 |
| Unsupported | 2434 |

Correct among the supported parts: 91.1 %.

## Regressions


0 regressions, 12 improvements.

## Unsupported

| Parts | Reason | Example |
|---|---|---|
| 565 | skFitSpline | 00004129 |
| 344 | shell | 00000316 |
| 332 | skText | 00009907 |
| 164 | an imprint face that names several regions | 00008265 |
| 146 | an imprint edge named by the order of intersections | 00007485 |
| 119 | transform | 00004391 |
| 101 | extrude hasDraft true | 00009109 |
| 75 | extrude second direction on the side of the first | 00008944 |
| 55 | a region closed by the face of the sketch | 00007010 |
| 44 | edge query makeQuery SWEPT_EDGE | 00006068 |
| 43 | edges a true dependency tells apart | 00009508 |
| 36 | imprint of model geometry makeQuery IMPRINT | 00002289 |
| 34 | skEllipticalArc | 00031269 |
| 27 | loft face section | 00016167 |
| 25 | fillet crossSection FilletCrossSection.CONIC | 00023477 |

## TranslationFailed

| Parts | Reason | Example |
|---|---|---|
| 47 | an edge or a face named so | 00012562 |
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
| 25 | Fillet Operation.Blend.Unclosed | 00039647 |
| 19 | Fillet Operation.Blend.TooBig | 00039521 |
| 16 | Chamfer Operation.Blend.Unclosed | 00047613 |
| 16 | Fillet Operation.Blend.NoCap | 00029289 |
| 11 | Fillet Operation.Blend.NotManifold | 00053161 |
| 9 | Fillet Operation.Blend.Unsupported.Support | 00088895 |
| 8 | Extrude Operation.Boolean.NotManifold | 00189517 |
| 8 | Sweep Operation.Sweep.AxisNotInPlane | 00030209 |
| 7 | Fillet Operation.Blend.Unsupported.RunOut | 00237449 |
| 6 | Fillet Operation.Blend.Unsupported.Overflow | 00368717 |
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
| 97 | volume | 00024747 |
| 27 | 2 bodies (1 solids) instead of 1 solids | 00036121 |
| 26 | 2 bodies (2 solids) instead of 1 solids | 00078364 |
| 16 | 1 bodies (1 solids) instead of 2 solids | 00067951 |
| 10 | area | 00165475 |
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
| 00006379 | 29758 | Correct |
| 00170374 | 17964 | Correct |
| 00184895 | 11062 | Unsupported |
| 00940605 | 8879 | ReferenceFailed |
| 00452216 | 7928 | Correct |
| 00297916 | 7736 | Correct |
| 00546993 | 7572 | Correct |
| 00164463 | 7539 | Correct |
| 00124464 | 6865 | Correct |
| 00229646 | 5721 | Unsupported |
| 00589301 | 5371 | FeatureFailed |
| 00009641 | 4756 | Correct |
| 00431181 | 4345 | Correct |
| 00283098 | 4323 | FeatureFailed |
| 00768931 | 3927 | Built |
