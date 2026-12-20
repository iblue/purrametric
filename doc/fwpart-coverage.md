# Where the 498 fwparts lose coverage

## Goal and principle

Recover editable parts while retaining each part that already works. The [compatibility contract](fwpart-compatibility.md#principle) puts construction in the kernel and transfers the user's selections and parameters through the translator. Diagnose a file by the first construction that changes its meaning. Test a proposed repair by following the rest of the tree and by keeping existing successes green.

The initial run on `a74ef3425` reproduced **391 direct matches out of 498**. Integrating the [assembly importer](#1-preserve-the-reference-environment-of-a-pattern) raised that to **393/498 (78.9 %)** with all prior successes retained. One further file meets the independently validated result for `cannot-fillet`, leaving **104 open**. The next four candidates are shallow-wall caps. A single selected Edge turning into several Edges here affects multiple operations. A Thicken whose walls overlap can reuse existing geometry.

The [follow-up investigation](fwpart-failures.md) verifies the shipped assembly changes, compares 794 rollback positions across the 104 unresolved files and isolates a further candidate in the pinion axis. The [file index](fwpart-failure-index.md) lists the evidence for each history.

## Order of work

| Order | Files at stake | What has been demonstrated | Remaining work |
|---|---:|---|---|
| 1. Component patterns | 2 | Both match and keep editable patterns, with their mates holding after a save, reopen and count edit | Complete for the counted files |
| 2. Fillet ending below a wall | 4 in two histories | A paused prototype matches all four volumes and breaks an unrelated passing file | Isolate the material boundary rule and resolve the unclosed cap test |
| 3. Thicken of an extruded strip | 3 in one history | The existing planar wall construction gives the requested result, including beyond first contact | Share regularization, retain the two features and their names |
| 4. A selected rim split into Edges | 1 full replay, 2 later stops | Carrying both selections along the whole old rim brings one final area within 0.23 % | Transfer the extent of an Edge across splits, verify against partial selections |

Six further matches take the direct score past 80 %. The eight remaining candidates together would give **401/498 (80.5 %)** if retained without losses. The three Thicken files require a geometry change. The two measurement aborts also deserve investigation because they are kernel bugs. Neither has a verified final measure yet.

## Why the first stop misleads

The tables and rollback counts below describe the initial run. The two unresolved assembly placements have since been fixed.

| Result | Files | What it establishes |
|---|---:|---|
| Matching earlier measure | 391 | 332/419 in the corpus, 59/79 in downloads |
| Earlier result independently disproved | 1 | Existing exception at F52, kept separate |
| Kernel feature fails | 81 | The old feature was translated far enough to try a construction |
| Unresolved reference | 7 | Five Edge selections and two placements before mates |
| Unsupported translation | 7 | Three centre-line lofts, two guided sweeps, an axis and a point of an entity |
| Complete, different measure | 9 | Six volumes and three sheet areas |
| Complete, measurement aborts | 2 | Both first fail to measure after a Fillet on a Body of revolution |

Of the 95 stops, 47 are at the last feature and 48 have more features behind them. There are 74 distinct sequences of located feature records up to and including the stop. Equal sequences identify repeated inputs. Different sequences can still exercise the same geometry. For the 81 construction failures, group by the operation that actually reports the failure. For example, a mutual Trim can stop inside Knit.

| Operation | Files | Distinct sequences | Last feature |
|---|---:|---:|---:|
| Fillet | 30 | 21 | 16 |
| Thicken | 11 | 8 | 9 |
| MeowNurbs | 10 | 9 | 6 |
| PipeCut | 6 | 4 | 3 |
| TrimSurface | 6 | 3 | 1 |
| Hollow | 4 | 3 | 1 |
| Draft | 3 | 3 | 2 |
| Knit | 3 | 3 | 2 |
| Chamfer | 2 | 1 | 2 |
| Freeform | 2 | 2 | 0 |
| Lip | 2 | 2 | 2 |
| Extrude | 1 | 1 | 1 |
| Sweep | 1 | 1 | 1 |

I rolled back all 93 stopped standalone parts to the feature before the stop. Nine were already outside the benchmark tolerance. Another ten had a different number of sheets. In 73 the compared quantity and sheet count agreed within the test. For `fillets-dead-slow-6-1s` the saved rollback is at 6 of 8. Advancing to 7 to examine the input to F17 fails in the earlier kernel at F16. The normal whole-file verdict includes translation behind the saved rollback.

| Files | Earlier divergence, with the earlier result first | Later symptom |
|---|---|---|
| `extend-fillet-ring`, `thicken-boss-sheet-nearly-tangent`, `Check-With-Energy-Solver` | F66 Delete Face with fill, 37,523.56 vs 36,746.80 mm³ | F69 Edge resolution twice, F81 continuity once |
| `fill-ripples-on-strip-202022` and `F51-ripples-meowNURBS` | F24 Fill adds 4,632.74 vs 4,396.32 mm². After mirroring and F35 Knit the volumes differ by 1.234 % | F37 Fillet overflow |
| `fillet-slot-rim-over-its-end-round-162146` and `chamfer-slot-rim-mitres-160114` | F40 Fill with six guides, 255,390.06 vs 251,379.38 mm³ | F89 Fillet consumes an Edge, F56 Freeform finds no chart |
| `p06-mouse-freeform` | F3 Freeform, 144,979.84 vs 147,686.53 mm³ | F5 curvature-continuous Fillet |
| `PolygonShit` | Extend differs by 0.29 % at F8, 2.46 % at F9, 4.23 % at F10. F11 Trim leaves 35,215 vs 43,123 mm² | F13 Edge resolution |

A first difference is a place to investigate. Later features can remove it. In `mirror-missing-fillet` the F17 Fill volume differs by 1.55 %, then after removing Faces and trimming the sheet area is within 1.03 %. Conversely, a repeated feature can amplify a small difference.

## Four changes worth isolating

### 1. Preserve the reference environment of a pattern

Both assemblies stopped at F3 because the earlier locator lacked the placement of F2.1 just before the mate. With fresh inputs from the [updated locator](../app/public/earlier/SOURCE.md), the original importer reached the component patterns at F12 of `flange-coupling-assembly` and F25 of `nema17-stepper-motor`. The references contain six copies at F12, three at F25 and seven at F34.

The [assembly importer](../kernel/crates/fwpart/src/assembly.rs) now resolves references where the old mate saw them, then checks the equations at the old final poses. An [imported pattern](../kernel/crates/fwpart/src/assembly/pattern.rs) remains editable if its motions reproduce every old copy within linear resolution. A skip removes every seed at one position. If a later mate moved one copy independently, the importer therefore retains the complete set of copies as fixed components at their recorded poses, sharing the seed definitions.

The initial draft of the shared layout reader accepted only world axes. That broke the sketch-line axes in `gb-cluster-gear`, `gb-output-gear-z36-m125` and `gb-pinion-z12-m1`. The [layout reader](../kernel/crates/fwpart/src/patterns.rs) now takes the document's [axis resolver](../kernel/crates/fwpart/src/planes.rs). This keeps the part references and shares the count, spacing, signs, drivers and skips. All three gears still match.

A volume comparison cannot detect a misplaced component. For each of the three assemblies I also checked the placements of the members against the earlier locator, using the axes and all eight corners of each definition's bounding box. The maximum displacements below held both after import and after reopening the native file.

| Assembly | Native volume in mm³ | Earlier volume in mm³ | Members | Mates holding | Editable patterns | Max corner displacement in mm |
|---|---:|---:|---:|---:|---:|---:|
| Flange coupling | 260,083.922516 | 260,083.922119 | 10 | 8 | 1 | 4.61 × 10⁻⁹ |
| NEMA 17 stepper motor | 60,732.065865 | 60,732.065868 | 20 | 22 | 2 | 2.01 × 10⁻⁸ |
| Hair dryer housing | 114,192.271496 | 114,193.146859 | 2 | 0 | 0 | 0 |

Increasing each pattern count by one after reopening took the coupling from 10 members to 12 and the motor from 20 to 21 and then 22. All 30 mates held. The [unit tests](../kernel/crates/fwpart/src/assembly/pattern/tests.rs) also move the seed, verify skipped indices in a two-direction grid and cover a moved copy in a multi-seed pattern. The [browser tests](../app/e2e/earlier-file.spec.ts) start with unlocated old files. All three real assemblies still report untranslated material.

I regenerated all 498 counted references in the cache of module `6e592df7d2d9` and compared them with the same keys from `e22d8a1bb6eb`. Every earlier benchmark quantity was unchanged, although 204 files had changed feature data. A second independent run of the locator reproduced all 498 located files byte for byte. The file-by-file replay gained the two assemblies, lost no file and changed no other verdict, stopping feature or cause group. The resulting 393 matches comprise 334/419 from the corpus and 59/79 from downloads.

The final native replay used `pm-testing` (SHA-256 `bea93161e121f2475264fb28bdf3d2caeecac133408badbb14b2befae7e099b1`) from the working tree on `a74ef3425`, including concurrent edits to surface regions and frames. The assembly results agree with the earlier isolated experiment. Ten pre-existing matches or independently validated files had a different relative error from the saved baseline. Repeating those ten with the same binary and the earlier locations reproduced six of the changes. The other four differences attributable to the new locations were at most 1.42 × 10⁻⁸ in relative error. No tolerance changed.

The two assemblies excluded for errors in the earlier kernel were checked separately. `nema17-gearmotor` reaches the end with its two failed inserts suppressed. Its 44 nonzero explosion offsets survive reopening. The 43 present targets move as specified, and the step for the suppressed cover remains attached to it. `js-joystick` opens up to the [width mate spanning both grip halves](mates.md#state-of-the-implementation) at F92. The left and right halves stop at their own Lip features F66 and F48. Neither assembly contributes to the gain.

### 2. Bound a cap by the material it actually crosses

Of 30 Fillet stops, 16 are circular, 10 curvature-continuous and four conic. Only one curvature-continuous stop is the last feature. Four circular `NoCap` files are the two histories `fillet-246-0` and `seq-451` with copies. In the first a radius of 3 mm runs below a recess wall only 2 mm deep.

[The cap walk](../kernel/crates/operations/src/blend/cap.rs#L367) looks for the section end along the support boundary and handles continuations past a Vertex. The missing distinction is where the continuation lies relative to the material. The wall can end before the section reaches it. Follow the actual intersection to the material boundary, accounting for the intervening Face and the cut of the continued wall through the support. Test the same geometry with wall depth on both sides of the radius, reversed and split Edges, and the mirrored notch.

I replayed 13 selected files against the existing corner executable in the worktree of a paused branch. It matched the four notches to within 1.22 × 10⁻¹⁰ relative and recovered `fillet-pyramid-apex-two-opposite`. It lost `fillet-mitred-sweep` at a crease. Three other files got past the corner and stopped at Hollow with `SurfaceEnds`. The paused branch also records a failing notch test and two corner accuracy failures. The fifth gain is excluded from the estimate. The crease angle threshold has no place in a repair of the wall. The work spans the cap walk, end Face construction and stitching. Cost scales with the incident Faces and boundary intersections on each continued section.

### 3. Give equivalent swept material the same boundary

The two `thicken-walls-run-through-each-other` files and `p18-pinched-u-thicken` have the same input through the stop. F2 extrudes the open U by 40 mm. F3 offsets it inward by 3.5 mm. [Thicken](../kernel/crates/operations/src/thicken.rs#L359) plans the skins and sides. The check finds crossing Loops. [Thin Extrude](../kernel/crates/sketch/src/wall.rs#L623) already arranges a planar wall and keeps the region with winding at least one, as specified for [thin features](thin-features.md). [Solid offset](../kernel/crates/operations/src/solid_offset.rs) uses the same material invariant.

I replaced the two operations in a temporary input by a thin Extrude from the same sketch and the same side. The earlier reference below is always the original Thicken. The earlier application's own thin Extrude rejects this direction at the larger thicknesses.

| Thickness in mm | Earlier Thicken in mm³ | Current Thicken | Current thin Extrude in mm³ |
|---:|---:|---|---:|
| 2 | 11,908.453251 | agrees | 11,908.453251 |
| 2.9 | 17,091.122873 | agrees | 17,091.122873 |
| 3 | 17,660.226472 | agrees | 17,660.226472 |
| 3.1 | 18,227.980342 | crossing Loops | 18,225.805086 |
| 3.5 | 20,406.618552 | crossing Loops | 20,406.618552 |
| 4 | 22,947.980248 | crossing Loops | 22,947.980248 |

The leg ends are 3 mm either side of the centre, with slope `m = 7/60`. The inward motion of each end in the gap direction is `t / √(1 + m²)`. First contact is at `t₀ = 3√(1 + m²) ≈ 3.02035 mm`. At 3.1 mm the 2.175255 mm³ excess of the earlier result agrees with the small triangular overlap `40(t − t₀)² / m`. At 3.5 mm the surface areas also agree to better than 0.000001 mm². The contact value is a prediction for this specimen only.

Keep F2 and F3 editable. Factor the oriented planar arrangement below both callers and retain the source intervals of its boundary for naming. A prismatic sheet admits this reduction if its sweep and the offsets commute, including the end conditions. Compare it to the ordinary skin where the wall is simple. Check first contact, reversal, a split leg and a subsequent reference to a surviving Edge. After intersection finding, the graph and its provenance require space proportional to the segments and crossings. A general sheet still needs spatial regularization. Substituting a thin feature in the importer would lose the sheet and references to it.

### 4. Transfer the selected extent, including after a split

In `extend-fillet-ring` the old reference on F65.B0 denotes one rim of a slot. I placed the pick on each straight and at the middle of each semicircle in turn. The earlier locator returned the same resolved point for each pick at each of F66 and F75. The earlier part ended with the same 2,310.483831 mm² in all four trials.

Here the rim consists of four Edges. [Reading an Edge](../kernel/crates/fwpart/src/document.rs#L683) prefers the resolved point to the pick. [Delete Face with fill](../kernel/crates/fwpart/src/surfaces.rs#L617) looks for the first nearby override separately for each new Edge. Two Edges touch that point. [Extend](../kernel/crates/fwpart/src/surfaces.rs#L1194) resolves [one Edge](../kernel/crates/fwpart/src/locate.rs#L255). The same old selection has different extents in the two consumers.

| Control on F66 | Here in mm³ | Earlier in mm³ |
|---|---:|---:|
| Default G0 with the located G1 override, two Edges here | 36,746.80 | 37,523.56 |
| Original pick used instead, one Edge here | 35,823.22 | 37,523.56 |
| G1 on the full rim | 37,548.61 | 37,523.56 |

F63 already differed by 0.126 %, but F66 removes that Face. Carrying the selected rim through F66 gets past F69. Extending one Edge at F75 leaves 1,892.411 mm². In a temporary located input I expanded both selections to the four pieces. It completed at **2,315.618 mm²**, 0.222 % from the original reference. On the related parts, restoring the G1 rim moved the failure to F73 Thicken (`EdgeLost`) and F82 PipeCut (`IntersectionFailed`). They remain open.

Record enough of the selected path to identify its oriented extent, incident Faces and closure. Map the path once to a unique covering chain with compatible incidence. Use that result for both feature references and per-Edge conditions. A point cannot determine the end of a selection. Flooding through tangent Edges would also cross intentional stops. Test partial rims, reversed paths, seams, new splits and touching unrelated chains. A merged Edge may need to be split to express a partial condition. Ambiguous coverage must remain explicit. This needs locator data, cache renewal and correspondence shared by the consumers. With indexed incident candidates, traversal and storage scale with the visited Edges plus the projections needed to establish coverage.

## What to fix next in the architecture

**Image agreement in the skin.** Six Thicken stops are `EdgeLost` and two are `SurfaceEnds`. The five F31 tube files now reach `EdgeLost`. [The skin](../kernel/crates/operations/src/skin.rs#L1304) compares paired image points at global linear resolution, including [at a Vertex](../kernel/crates/operations/src/skin.rs#L3050). Two images can be far apart along a Surface yet each lie on the other incident Surface within the tolerance of the Edge. The [existing skin proposal](fwpart-compatibility.md#the-skin-at-an-edge-that-is-tangent-only-within-its-tolerance) gives the measured gap and normal variation. Implement agreement by mutual incidence and a resolved crossing consistently for the Edge, its PCurves and the Vertex solve. This costs projection, fitting and tolerance propagation. All 14 reorderings and reversals tested on `mirror-missing-fillet` still lost the Edge. Four of the five tubes end at F31, but F17 fairing already differs on the representative. Count gains only after measuring the finished solid.

**Disconnected tools.** All six TrimSurface failures have different sheet counts before the stop. Five `MeowLoftCircl` inputs have three sheets there and six here after F21. `trim-loft-by-tangent-arcs-keeps-corners` has seven vs nine. Two mutual trims that stop inside Knit have two vs three. The two `NotClosed` fills have three vs five after a split first visible at PipeCut. These are ten observations of lost grouping or different connectivity. A sheet count alone cannot identify the cause. Preserve which pieces constitute a single tool, classify the cut regions against the intended tool and audit the selected side. [The trim decision](fwpart-compatibility.md#the-trim-of-a-tool-that-does-not-divide-the-target) records a conflict between keeping each arc's own corner and intersecting the kept sides of every arc. Silently accepting a no-op would erase a real operation.

**Fairing and continuity.** A Fill or Delete Face with fill occurs at or before the stop or end of 39 open files. Counting the complete histories gives 53 because some Fills have never run. Another 44 accepted files use these features. [The translator](../kernel/crates/fwpart/src/surfaces.rs#L347) maps minimum variation, curvature and meowNURBS to one fairing and drops tension. F24 with variation and tension 0.15 leads to 1,026,623.881 vs 1,013,959.124 mm³ at F35. Its sibling `knit-solid-over-a-sliver-below-a-micron` explicitly requests meowNURBS at F24 and yields 1,013,983.921 vs the same 1,013,959.124 mm³. Both still hit F37 overflow. Preserve the requested objective as an editable parameter and check boundary fit independently. Solver work alone cannot explain the overflow. For `fill-band-rounded-square-to-round`, 12 order controls span 253,082.72 to 253,086.31 mm³ against 257,365.15. Reordering cannot account for this gap.

**Measurement at poles.** The third feature, F9 in `fillet-globe-rim-through-the-poles-large-101922` and F153 in `ellipse-cut-touching-a-revolution-apex-104751`, is sufficient. Both measure correctly after F3 Revolve. The second fails before the ellipse at F161. Reversing the axis and compensating with the direction flag preserves the failures. Mass analysis constructs a [planar region](../kernel/crates/analysis/src/tessellate/region.rs). One reports crossing Loops at a chord of 0.00003941 mm. The other assumed that a free meridian exists, in the tessellator that cut a periodic Surface open along a seam; the [tessellation](tessellation.md) that replaced it triangulates the Surface as it closes and needs no such line. First verify the lifted PCurves, winding, closure and pole sides on the post-Fillet Face. If those are valid, the region should exist: the Loops are chains that close around the period ([the rim of a Face](tessellation.md#2-the-rim-of-a-face)). Relaxing the chord tolerance cannot establish the validity of the region.

**Questionable references and missing geometry.** Four conic rounds stop at `TooBig`. Before rounding, both kernels give 251,327.412 mm³, the volume of a cylinder of radius 20 mm cut by a plane at mean height 200 mm. The earlier convex rim round adds 2,042.417 mm³ in three files and 430.742 mm³ in `p09-oblique-rim`. Validate the section and retained material independently before pursuing those target volumes. None has been reclassified. Four other files hit the documented [fold of a pipe](pipe-cut.md#folds). Building its envelope past the fold is substantial geometry work.

**Controls on changing the operation.** Forcing meowNURBS on the two `fillet-thickened-fill-tube` histories improves the final volume from 484.27 to 486.55 mm³ against 489.78, enough to pass. Forcing the plate on `mirror-missing-fillet` moves the F31 failure back to F17. Changing `p02-lens-pocket` from a G2 fill to a patch returns 226,194.671 vs 226,194.665 mm³. These substitutions change the user's requested operation or objective. They are useful controls on what shape the feature ought to reproduce and are excluded from the estimate.

## All nine complete files with different measures

| File or pair | First useful comparison | Final relative difference |
|---|---|---:|
| `p20a-propeller` | F7 Loft adds 901.82 vs 954.90 mm³ to the same hub. F8 repeats it five times. The expected error from the blade is 5 × 53.08 mm³ and the measured error at F8 is 265.41 mm³. F9 changes that by less than 1 mm³ | 1.915 % |
| `classa-freeform` | F2 agrees. F3 Freeform produces 141,323.99 vs 145,024.83 mm³. F6 Hollow reduces the relative error | 1.090 % |
| `fill-band-rounded-square-to-round` and `MeowLoft` | The two sheets at F6 agree to 0.046 %. F7 Fill yields 257,365.15 vs 253,084.36 mm³ | 1.663 % |
| `fillet-thickened-fill-tube` and `Bug-Fillets-on-any-edge-takes-ages` | F9 Trim leaves 492.26 vs 485.91 mm². The sheet passes the 2 % test, then F11 Thicken gives 489.78 vs 484.27 mm³ | 1.125 % |
| `add-an-auto-trim-option-to-create-a-soli` | F24 Extend adds 25.00 vs 1,378.79 mm² to a part already 1.13 % apart. Inspect the selected extent on F20.X0 | 7.905 % |
| `fill-tangent-cap-over-scalloped-rim/ring-to-circle` | F8 leaves two sheets within 0.20 %. F9 Fill gives 38,370.96 vs 34,523.94 mm² | 10.026 % |
| `fill-dome-extended-band-212431` | F15 Extend already differs by 8.76 %. F17 Fill increases the discrepancy to 61,113.08 vs 29,562.64 mm² | 51.626 % |

## Measurement and controls

The direct score compares total solid volume within 1 % whenever either side has nonzero volume. Otherwise it compares total sheet area within 2 %, using the earlier display mesh. Relative difference uses the larger absolute measure as denominator. Of the initial 391 matches, 356 compare volume, including 12 with sheets, 28 compare nonempty sheets alone and seven have neither nonzero volume nor sheets. Fourteen matches have different sheet counts. Keep the score stable and track sheet counts, sheet area on mixed parts, component poses, selection coverage and edit tests alongside it. The score cannot establish the fidelity of a feature tree.

The [diagnostic](../tools/fwpart_compat.py) used to blame an earlier prefix for a later translation stop. [Part translation](../kernel/crates/fwpart/src/lib.rs#L345) reads the full history and measures at the rollback. Truncating the input changes the context seen by the translator. `--diverge` now accepts a measured prefix if the stop lies strictly after it, suppresses the partial result at a failure, and reports changes in mm³ and mm² independently. The whole-file scoring function is unchanged. For example, the U now agrees at F2 within 0.02 % and stops at F3. The slot rim comparison now finds F40 ahead of F89.

The initial run used the 498 counted keys from the `3ef5836eb` baseline, the earlier module `e22d8a1bb6eb` and a native debug `pm-testing` from clean `a74ef34253267baa78e573776125e1e43fb35680`, SHA-256 `41eee628cddde69e478709407c2c0b6975df8371799c99b168619c8a21679f42`. The earlier full-file measures were cached. Both complete native runs had zero files gained, lost or moved from the baseline. The diagnostic change left every recorded difference intact. The sequence grouping uses the old feature array through the stop including its located data, with sorted JSON object keys and no document metadata.

The investigation includes 304 distinct rollback positions across 104 files and 116 order or reversal controls on ten Fill inputs. Positions were chosen to bracket construction changes. Only the pre-stop comparison was systematic across all 93 stopped parts. The cap replay used the existing executable from the paused branch, SHA-256 `604bbbb73528040136534a8fe6a92192caacf201041067901e7d7332bce162ec`. The initial experiments used isolated builds. The subsequent assembly integration changes the shipped locator and translator. It keeps the baseline and source files intact.

To reproduce the two prefix checks with a built translator and the reference cache, run these from the repository root.

```sh
systemd-run --user --scope -p MemoryMax=6G python3 tools/fwpart_compat.py \
    --set corpus --only fixtures/thicken-walls-run-through --diverge
systemd-run --user --scope -p MemoryMax=6G python3 tools/fwpart_compat.py \
    --set corpus --only fillet-slot-rim-over-its-end-round --diverge
```
