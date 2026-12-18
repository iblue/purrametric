# What still prevents complete fwpart coverage

## Goal and principle

Open all 498 counted files as editable parts with the intended material, references and parameters. Keep the [compatibility contract](fwpart-compatibility.md#principle) and the original denominator. For each file, find the earliest reproducible discrepancy, isolate the failed construction, and follow any repair through the remaining features. A failed trial with changed parameters diagnoses a limit. A successful trial with changed parameters earns no coverage.

**The clean build of `e01b4965c` matches 393/498 directly (78.9 %).** All three counted assemblies match. The [independent measurement](../tools/fwpart_compat/disproved.json) of `cannot-fillet` brings the accepted total to **394/498 (79.1 %)**. The [file index](fwpart-failure-index.md) accounts for all **104 outstanding files**. Of these, 93 stop, nine finish with a different measure and two finish but abort during measurement. Of the 93 stops, 12 occur in translation and 81 occur during a kernel operation. Fillet and Chamfer account for 32, followed by 20 in Thicken, Hollow, Draft and Lip. Some of those operations receive different geometry or selections from the earlier application.

## Order of work

| First investigation or repair | Files exposed | Evidence and limit |
|---|---:|---|
| Preserve the pinion axis | 1 | The full tree matches when given the same line. Preserve its dependency on the cylindrical Face. |
| Bound end caps by material | 4 Fillets and 2 Chamfers | Three histories reach a stitch with no path. The earlier prototype recovered the four Fillets with a regression elsewhere. The Chamfers are controls for the same missing path. |
| Regularize the inward offset of an extruded strip | 3 | One history. The [planar construction](fwpart-coverage.md#3-give-equivalent-swept-material-the-same-boundary) already matches the volume at the requested thickness. |
| Transfer a selected rim across splits | 3 related histories | [Expanding the selected extent](fwpart-coverage.md#4-transfer-the-selected-extent-including-after-a-split) recovered one whole result and exposed two later failures. |
| Repair the measurement of Faces through poles | 2 | Both trees finish. The first unmeasurable state in each follows a Fillet, before the final Extrude in one. Their final volumes remain unknown. |
| Resolve how a tool with disconnected pieces cuts a sheet | 8 | Two mutual trims, one pair of corners and five cylindrical trims. The experiments below isolate three different effects. |

Six further direct matches would take the score past 80 %. The four Fillets, three strips, pinion and one rim would give **402/498 (80.7 %)** if every original file passed without losses. This is a set of candidates. Only an unmodified end-to-end rerun can establish gains.

There are **47 last-feature stops** in 37 distinct histories, **46 earlier stops**, and **236 unvisited feature records** after the stops, including five beyond a saved rollback. Within the saved histories the unvisited records include 41 Fills and 13 Hollows. A failure at the last feature can itself be behind the rollback. `fillets-dead-slow-6-1s` saves six of eight features, the earlier kernel fails at seven when advanced, and translation visits all eight and stops at eight. Keep saved-state agreement and editability of the rest of the tree separate.

### What it would take to reach 100 %

Even if all nine candidates succeed, 95 files remain. The work with the widest reach is in three shared decisions.

1. **Which boundary did the user select?** Carry the extent and incident Faces of an old selection through splits, and keep the membership of a disconnected tool through a cut. Verify the retained pieces and their names after an edit.
2. **Does a valid construction exist across a change of topology?** A continuing contact, disappearing wall or collapsing Edge can require a different boundary. Construct the retained material and check its Loops and incidence. Explicitly distinguish a geometric obstruction from failure to trace or fit a solution.
3. **Which shape is intended among many valid fits?** Preserve fairing, tension and guide constraints. Compare boundary deviations, contact order and per-feature contributions to mass. Include the 44 accepted files already using Fill or Delete Face with fill as controls.

Track direct agreement and independently validated departures side by side. Reaching 498 accepted results requires evidence for each departure. Literal agreement with all 498 earlier measures would conflict with the existing independent result at F52. For every repair, rerun the original unedited files through the end, record newly exposed stops and check every previous match. A change to the comparison tolerance would not establish geometric correctness.

## Where the first difference occurs

Across the 93 stopped files, **17** go outside the benchmark before the stop. In nine the discrepancy persists to the last measured input. In eight the score comes back within tolerance. Another **15** have a different sheet count somewhere without exceeding either measure tolerance. The remaining 61 include one with only sketches ahead of the stop. A sheet count can differ when a single earlier key represents disconnected pieces stored here as separate Bodies.

| First out-of-tolerance measure in a stopped file | Files | What happens next |
|---|---:|---|
| F17 Fill on the tube | 5 | Volume differs by 1.547 %. Later Delete Face and Trim change the comparison to sheet area, which agrees within 2 %. All five still lose an Edge at F31. |
| F4 Surface Extrude through both sides | 3 | Tool area differs by 17.16 %. The next Trim consumes the tool and the discrepancy goes away. |
| F40 guided Fill | 2 | The changed solid reaches either F56 Freeform or F89 Fillet. |
| F66 Delete Face with fill | 3 | The rim condition affects the result before the missing reference or subsequent continuity failure. |
| F35 Knit | 2 | The changed area of F24 Fill becomes a 1.234 % volume discrepancy when the shell closes. A related input with a matching volume still hits the same overflow. |
| F3 Freeform | 1 | The change persists through F4, before F5 asks for a curvature-continuous Fillet. |
| F9 Extend | 1 | F8 already differs by 0.29 %. The first difference over 2 % is at F9, reaching 18.34 % after F11 Trim. |

The nine completed mismatches are localized in [the final-measure comparisons](fwpart-coverage.md#all-nine-complete-files-with-different-measures). In particular the propeller first exceeds tolerance at F8, but the per-blade error starts at F7. The two aborts first occur at F9 and F153, as in the [analysis of pole crossings](fwpart-coverage.md#what-to-fix-next-in-the-architecture). No completed file was reclassified.

## The construction decisions behind the failures

### A blend section and its ends

The 30 Fillets and two Chamfers have several independent failure modes. The comparison of both kernels traces the 21 distinct prefixes, tests the resulting material and continuity, and identifies the architectural work they share.

* **Missing paths.** In `fillet-246-0` and `seq-451` the cap walk fails to continue and the cross section lacks a required crossing. A subsequent stitch attempt and the Chamfer in `seq-38` all have **zero** paths between the anchors, already before [the alternatives are filtered](../kernel/crates/operations/src/blend/stitch.rs#L5175). Halving the size passes all three constructions. Changing how paths are ranked cannot create the missing one. Inspect which intersections and trims supplied the anchors, starting with the [material boundary of shallow walls](fwpart-coverage.md#2-bound-a-cap-by-the-material-it-actually-crosses). All six files end at this operation.
* **Curvature continuity.** Six G2 Fillets reach a [procedural Surface definition](../kernel/crates/geometry/src/blend_surface.rs#L951) that can represent circular, chord and certain conic sections. The G2 section reaches the unsupported return. Three other G2 Fillets reach the corner but [the corner asks for a circular ball](../kernel/crates/operations/src/blend/trace.rs#L2713). [`constant_size`](../kernel/crates/geometry/src/blend.rs#L971) deliberately returns no radius for this profile. In all five distinct histories these refusals persist at a quarter radius. Changing just the failing profile to circular passes the step in all five. This requires a section model that carries the requested contact order and end conditions into the corner. A scalar radius alone loses them. The work includes fitting the section field, its contact PCurves and the joint. The tenth G2 failure is an intersection at the end of two earlier rounds.
* **Circular corners.** The two four-sided pyramids take the same [sphere test](../kernel/crates/operations/src/blend/trace.rs#L2750). The centre found from three supports fails the radius check against the incident Faces. Two opposite selected Edges instead reach a mitre at a crease. Half and quarter radii leave all three refusals intact. A corner needs a boundary from all participating contacts. A common sphere is a possible solution only when it satisfies all of them.
* **An ambiguous error.** `TooBig` can report a [folded band](../kernel/crates/operations/src/blend/trace.rs#L5650) on the roof ridge or [a missing section](../kernel/crates/operations/src/blend/trace.rs#L424) during a march. These call for different investigations. Losing a section says nothing conclusive about physical clearance.

### A controlled oblique rim

I varied the cut plane of the radius 20 mm cylinder about its mean height of 200 mm, with a circular or conic (`ρ = 0.9`) section. The following are **changes** in solid volume in mm³ from the unrounded cylinder, 80,000π mm³. Values in the first two columns are from the earlier kernel. The last two columns show whether the current kernel constructs both profiles at that radius.

| Inclination | Circular, 3 mm | Conic, 3 mm | Here at 3 mm | Here at 0.75 mm |
|---:|---:|---:|---|---|
| 0° | −234.577 | −13.303 | both build | both build |
| 30° | −336.967 | −12.149 | both build | both build |
| 45° | −504.816 | −4.110 | both build | both build |
| 60° | −871.531 | +41.253 | both stop | both build |
| 70° | −1,430.460 | +187.927 | both stop | both build |
| 75° | −1,986.429 | +430.742 | both stop | both stop |
| 82° | −3,910.477 | +2,042.417 | both stop | both stop |

At 60° both profiles lose the [march of cross sections](../kernel/crates/geometric-algorithms/src/blend_build/chunks.rs#L704) on the way to π. The original conics at 75° and 82° also stop during this march. There is an analytic control for the circular case. For a plane `y = 200 − x tan α`, the centre of a ball of radius `r` tangent inside both supports lies at

`x = (20 − r) cos θ`, `z = (20 − r) sin θ`, `y = 200 − x tan α − r / cos α`.

The locus is an ellipse of minimum radius of curvature `(20 − r) cos α`. At 60° and 3 mm that minimum is 8.5 mm. The centre stays above the bottom and the entire ball fits inside the original cylinder below the plane. This gives a continuous set of contact points against which to test the march and its choice of parameter. It does not certify the full stitched solid or a conic profile.

At 70° and 0.75 mm the earlier conic **adds 0.275673 mm³** and this kernel **adds 0.275662 mm³**. Both pass the benchmark. A purely subtractive convex round cannot increase volume. Check the oriented boundary, self-intersection and containment in the original solid independently. The four original conics remain open. I stopped the two extra 15° circular controls after ten minutes each in the earlier kernel without a measure. The table excludes that inclination. Both built here with the same located rim as their conic counterparts.

### Offsets and changes of topology

The same final error hides different stages in [the skin](../kernel/crates/operations/src/skin.rs#L2600).

| Witness | Observation | Check before a repair |
|---|---|---|
| Five F31 tubes | [`branch_near` returns no branch](../kernel/crates/operations/src/skin.rs#L2685) after a starting sample was chosen. | Compare the offset images by mutual incidence under the Edge tolerance. Verify that a transverse branch is resolved before tracing one. |
| `thicken-shell-with-a-fill-band` | [No interior sample](../kernel/crates/operations/src/skin.rs#L2620) is usable as a non-tangent start. | Measure the image agreement before classifying a sharp Edge. A better branch follower alone cannot reach this case. |
| F41 on the mirror seam and `GlueGunPart(2)` | The underlying [offset error](../kernel/crates/geometric-algorithms/src/surface_offset.rs#L563) is `Focal` on the representative. At half and quarter thickness it becomes `EdgeLost`. | Bound regularity on the trimmed Face. `Focal` can mean regularity could not be established. Check image agreement separately. |
| Both handle grooves | [The new parameter interval](../kernel/crates/operations/src/skin.rs#L5140) loses positive length. The same collapse occurs at half and quarter width. | Track the incident Faces through disappearance of the Edge. |
| Two neighbour-consuming Drafts and the U | A quarter angle or half thickness passes. The requested size crosses a Loop or another wall. | Construct the boundary of the retained material through first contact, preserving provenance. The grip Draft still crosses at a quarter angle. |

The [proposed incidence rule and costs](fwpart-compatibility.md#the-skin-at-an-edge-that-is-tangent-only-within-its-tolerance) apply to the first two rows. Four PipeCut files also have a geometric size limit. On the saddle the requested radius is 8 mm and the reported minimum curvature radius is 2.935 mm. At 4 mm it still folds, at 2 mm the construction passes. On the second history the figures are 11 and 9.956 mm, and 5.5 mm passes the step. The [fold test](../kernel/crates/operations/src/pipe_cut/zone.rs#L461) protects the regular sweep. Passing through such a fold requires the exposed envelope of the swept volume.

### Three ways a trim can lose a piece

[Trim Surface](../kernel/crates/features/src/trim_surface.rs#L170) hands the tool Bodies to a Boolean. Both an empty result and a result with no detectable cut produce `NothingTrimmed`. An earlier sheet key may name several disconnected pieces. Keeping one side of every piece and classifying by the piece that cut a region are different operations.

* **Two corners.** In `trim-loft-by-tangent-arcs-keeps-corners` each arc alone leaves 4.906 mm² here and 4.905 mm² on the earlier mesh. Together they leave nothing here and 9.809 mm² there. On the other side both kernels retain the middle, 715.949 and 715.934 mm². The individual intersections work. This isolates the [open decision on side classification](fwpart-compatibility.md#the-trim-of-a-tool-that-does-not-divide-the-target).
* **Mutual trim.** In the F36 family each arc alone also succeeds on either side. For the original target side the two single-arc trials give 845.29 and 3,016.82 mm² here against 845.33 and 3,016.16 mm². With both arcs, [the reverse trim](../kernel/crates/fwpart/src/surfaces.rs#L888) leaves only 82.92 mm² of the Loft alongside two disconnected pieces of 762.37 and 1,455.79 mm² just before Knit. The earlier joined sheet is 3,778.46 mm². The deficit already exists at the inputs to Knit. A larger sewing tolerance cannot supply that material.
* **Five `MeowLoftCircl` files.** F6 leaves a wall of radius 30 mm and length 10 mm with one end disc, plus a separate sheet. The original F21 tool consists of two diagonal lines and two arcs extruded from the plane of the disc. With just one diagonal the earlier result on the target is **one Face of 942.16 mm²**, consistent with half the wall. Here it is **two Faces of 2,356.19 mm²**, half the wall plus half the disc. Extending the same tool equally through the starting plane gives two Faces of 2,353.98 mm² on the earlier mesh and the same 2,356.19 mm² here. With both lines alone this kernel keeps 1,178.10 mm². Adding either arc to the pair gives `NothingTrimmed` on the requested side. With the full tool the earlier target is 471.17 mm², consistent with a quarter wall. The other sheet keeps 6,885.37 mm² throughout.

The last experiment separates two questions. Which material does a cut retain where its tool starts on the end Face, and how should a tool piece that does not divide the target constrain it? The total pre-trim area agrees. Treating every no-op as success would hide both questions. A shared solution needs the grouping of the tool, the cut regions and the incidence of each region with its cutting Faces. That means retaining the region and seam graph through classification and naming. Verify each side, swapped order, reversal and tools that start on, before and beyond the target.

### Fill boundaries, fitting and intersections

| Observed error | What the trace establishes |
|---|---|
| Two `NotClosed` | The two F35 inputs have one open chain of four pieces and one of one piece. The corresponding endpoints are 0.001209 and 0.006116 mm apart. [Chain assembly](../kernel/crates/operations/src/meownurbs.rs#L454) never reaches fitting. Check the F21 PipeCut boundary against the sketch-derived chain. |
| Two `Folds` | The boundary chains close. [Construction of the profile band Surface](../kernel/crates/geometric-algorithms/src/meownurbs/profiles.rs#L553) fails and is reported as a fold at G0. This observation alone does not establish a self-intersection of the requested shape. |
| Three `OffEdges` | [The tolerance check](../kernel/crates/operations/src/meownurbs.rs#L651) needs 0.01456 mm for F99 and 0.02587 mm for each F7. In all three, the fit deviation multiplied by the existing margin of 1.5 already sets that value before PCurve errors can raise it. The model limit is 0.001 mm. |
| Two `ContinuityNotMet` | The G2 lens pocket [folds its fitted grid](../kernel/crates/geometric-algorithms/src/meownurbs/mod.rs#L941). F81 in `Check-With-Energy-Solver` reaches [the plate acceptance test](../kernel/crates/geometric-algorithms/src/meownurbs/plate.rs#L412) after the change at F66. That test combines regularity, position and tangency. The failing term remains to be isolated. |
| One `Surface` | The band between scalloped rims reaches [construction of a boundary PCurve](../kernel/crates/operations/src/meownurbs.rs#L661) on an already fitted Surface. |
| Two Freeform stops | The mapped chart fails on the part already changed at F40. The other part reaches [the test across the rebuilt Edge](../kernel/crates/operations/src/freeform.rs#L448) and misses G1. |

Separate positional fit, smoothness and freedom from folds in the evidence for every solve. A change to the requested fairing or tension can change later geometry even when fitting succeeds, as in the [fairing controls](fwpart-coverage.md#what-to-fix-next-in-the-architecture).

A second source of misleading labels is [the shared check for uncertain intersection regions](../kernel/crates/face-algorithms/src/face_face.rs#L175). The Extrude at F58, PipeCut at F33 and Knit at F92 each fail because the region cannot be excluded from either Face. No used branch ends there. The G2 Fillet at F90 also has a used branch ending in the uncertain region. In contrast, `Surf1` [finds a coincident interval on a third Face](../kernel/crates/operations/src/arrangement/table.rs#L1405). Retain the region bounds, incident branches and their relationship to the trimmed Faces when reporting these errors. The two Hollow failures in a Boolean still need the same isolation.

## The twelve translation stops

**One named axis.** In `js-throttle-pinion` F6 names the axis of F3.S.e2 and F7 patterns ten teeth about it. On a temporary copy I replaced F6 with a construction line through the centre of the root circle, normal to its plane, and let F7 use that line. Both directions give 243.525843515 mm³ and 339.619438084 mm² through F9, with centroid coordinates within 10⁻¹¹ mm of the earlier result. [The pattern reader](../kernel/crates/fwpart/src/patterns.rs#L228) has a narrower set of axis references than [the line resolver for planes](../kernel/crates/fwpart/src/planes.rs#L558). [`AxisChoice`](../kernel/crates/features/src/axis_choice.rs#L118) already accepts a Face. Preserve the named axis and its editable source, share resolution, and verify direction with a partial pattern and a moved centre. A full equally spaced pattern cannot distinguish reversal. This costs a dependency and resolution on regeneration, with no new geometric construction for the cylindrical axis.

**Five unsupported sweeps and lofts.** The translator explicitly refuses [centre-line Loft](../kernel/crates/fwpart/src/loft.rs#L43) three times and [guided Sweep](../kernel/crates/fwpart/src/solids.rs#L1120) twice. These are construction semantics. They require a frame and section law along the path and editable dependencies on the guides. Dropping the guides would change the feature. Separately, the ordinary Sweep at F23 translates but [the mitre requires straight motions](../kernel/crates/operations/src/sweep.rs#L1212) on both sides of an arc-to-line joint.

**Six correspondence failures.** The [Edge resolver](../kernel/crates/fwpart/src/locate.rs#L255) requires the same incident Face count. A candidate must lie within reach or be between the identified Faces. The trace below measures the nearest Edge with the required count, in mm.

| File and feature | Named Faces resolved | Reach | Nearest | What to track upstream |
|---|---:|---:|---:|---|
| `195134-extend-surface` F43 | 0 of 1 | 0.336 | 2.744 | At F41 the sheet has 25 Faces there and 33 here. Follow the chamfered rim through deletion. |
| `delete-fill-thicken-wall` F11 | 0 of 2 | 0.450 | 142.878 | The earlier Sweep split F4.S.e2. Follow the surviving pieces through Delete Face, Fill and Fillet. Volume agrees within 0.25 %. |
| `extend-fillet-ring` and `thicken-boss-sheet-nearly-tangent` F69 | 1 of 2 | 0.088 | 0.532 | The earlier F66 rim override changes the fitted shape. |
| `PolygonShit` F13 | 1 of 1 | 0.251 | 59.795 | A two-Face Edge passes within 5 × 10⁻¹⁴ mm of the pick. After F11 Trim the old rim pick lies on an interior Edge here. |

The sixth file is reported as unsupported. F115 in `fill-old-part-curvature-at-an-edge` already has a converted Edge. The nearer endpoint of entity e6 misses by 0.000152903 mm against [the sketch join distance](../kernel/crates/fwpart/src/sketch.rs#L491) of 0.0001 mm. Verify the source interval and the local Edge and Vertex tolerances. Increasing a global search distance cannot restore missing incidence or identify a split interval.

## Measurement and reproduction

* The clean native debug binary from `e01b4965cb90b1dd3dd4c2dd1c2559f03142ae0d` had SHA-256 `bbdf9789e5c442b5b62020299987e1847db5a865c187cc5d34183e35cde71365`. The earlier module was `6e592df7d2d9`. I replayed exactly the 498 counted keys from the `3ef5836eb` baseline against the cached earlier full-file measurements. The two assembly gains were the only verdict changes. There were 334 direct corpus matches and 59 direct download matches. The [comparison rule](../tools/fwpart_compat.py#L263) uses 1 % for volume or, without volume, 2 % for total sheet area against the earlier mesh.
* Grouping the located feature arrays through the stop or saved result by equality after sorting JSON object keys gives 69 stopped sequences and nine complete sequences. This omits document metadata. The previous locator gave 83 sequences across the same 104 files. Five corpus and download pairs now have identical located prefixes. Equality is useful for repeating a control. It does not imply identical later features.
* I regenerated every non-`sketch` prefix through the saved rollback or immediately before the first stop, whichever came first. All 794 earlier measurements succeeded. Temporary instrumentation in an isolated source export recorded the native feature count at each old feature boundary, measured the corresponding cached state and logged selected error sites. No stop position or reported cause changed. **744** positions matched, including **152** with a different sheet count, **33** differed in volume, **13** differed in sheet area and **4** aborted measurement across two files. The 794 positions include 440 distinct located sequences.
* I checked **133** positions independently with the unmodified executable. I included the last available position in each file and every position outside tolerance or unmeasurable, counting overlaps once. All numerical results and aborts agreed. For an individual case use `tools/fwpart_compat.py --set corpus --only thicken-ring-walls-of-a-tube-202400 --diverge --every` with the corresponding cache and binary. The [rollback comparison](../tools/fwpart_compat.py#L350) retains the full tree. It stops at a measurement abort. To inspect later states after an abort, set the rollback explicitly on separate copies and run `pm-testing translate-fwpart --measure`.
* In 38 distinct stopped histories I divided the failing radius, chamfer distance, wall thickness, draft angle or groove width by two and four. Nine passed the failing step at half size and 13 at a quarter. Six of eight profile controls passed the step after removing just the profile selector. These 84 trials keep the history and measure at the changed step. Later selections refer to the unchanged model and cannot validate the edited result. The separate tool trials retained the sketch constraints, marked omitted entities as construction, located the changed inputs again and compared both sides. The isolated cylinder controls ended at F22 to exclude downstream references. Original source files, score thresholds and exceptions are unchanged.
