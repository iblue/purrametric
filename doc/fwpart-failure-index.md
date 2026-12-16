# Index of the 104 unresolved fwparts

Use this index with the [diagnosis and controls](fwpart-failures.md). Each row groups files with the same located feature sequence through the stop or saved result. Names are relative to the corpus unless marked *downloads*. Each name omits the extension `.fwpart`. The numbers in parentheses give the position reached and the total feature count in each file, in name order. A complete file shows its final measurement difference or the measurement failure.

The first difference is the first measured rollback outside the volume or sheet area tolerance, or the first aborted measurement. A separate entry records the first unequal sheet count. Either can disappear later. A dash means no such observation in the measured prefix. Only sketches precede the stop in `p15-horn-sweep-guides`, so it has no measured prefix. Positions start at one. File lengths include features behind a saved rollback. Feature IDs are the labels in the old file.

## Fillet and Chamfer (32 files)

| Files | Stop or result | First difference | Sheet count first differs | Finding |
|---|---|---|---|---|
| `hard-bugs/fillet-overflow-past-rim/fillet-246-0` (5/5)<br>*downloads* `fillet-fehler/12-spring-end-fillet-246` (5/5) | FL fillet | — | — | NoCap. The continuation fails and the stitch has no path between anchors. |
| `hard-bugs/fillet-overflow-past-rim/seq-451` (7/7)<br>*downloads* `fillet-fehler/14-spring-end-seq-451` (7/7) | E5 fillet | — | — | NoCap. The continuation fails and the stitch has no path between anchors. |
| `hard-bugs/fillet-overflow-past-rim/seq-38` (7/7)<br>*downloads* `fillet-fehler/16-cap-too-many-faces-seq-38` (7/7) | E4 chamfer | — | — | Unclosed. The stitch also has zero paths between anchors. |
| `bug-reports/2026-10-19-131741-thicken-creates-invalid-geom/part` (6/7)<br>`bug-reports/2026-10-19-131820-thicken-creates-invalid-geometrry/part` (6/7) | F51 fillet | — | — | NotManifold. The retained sides of uncut Edges do not pair. |
| `bug-reports/2026-10-19-195652-cannot-extend-surface/part` (7/12)<br>`bug-reports/2026-10-19-201054-extend-surface-c0-knots/part` (7/13) | F37 fillet | — | — | Unsupported Surface. The procedural section has no curvature-continuous profile. |
| `tests/probe-parts/findings/shell-crosses-itself-demo-part/part` (4/14)<br>`tests/real-parts/classa-fillet-g2` (4/14) | F4 fillet | — | — | Unsupported Surface. The procedural section has no curvature-continuous profile. |
| `tests/probe-parts/p06-mouse-freeform` (5/12) | F5 fillet | F3 freeform | — | Unsupported Surface. The procedural section has no curvature-continuous profile. |
| `tests/probe-parts/p10-step-corner` (3/4) | F3 fillet | — | — | Unsupported Surface. The procedural section has no curvature-continuous profile. |
| `bug-reports/2026-10-14-164500-offset-of-fillet-ugly/part` (3/4)<br>`tests/probe-parts/findings/shell-of-g2-rounds-slow/part` (3/4)<br>*downloads* `shell-of-g2-rounds-slow` (3/4) | F3 fillet | — | — | Unsupported Vertex. The corner requires a constant circular ball. |
| `tests/fixtures/fillet-curved-pyramid-four-210510` (11/11) | F90 fillet | — | — | Unsupported Vertex. A sphere on three supports misses another support. |
| `tests/fixtures/fillet-pyramid-apex-four-151911` (6/6) | F20 fillet | — | — | Unsupported Vertex. A sphere on three supports misses another support. |
| `tests/fixtures/fillet-pyramid-apex-two-opposite-151911` (6/6) | F20 fillet | — | — | Unsupported crease at a mitre. |
| `tests/fixtures/fillet-cross-roof-apex-one-ridge-151556` (5/5) | F9 fillet | — | — | TooBig. The rolled band folds at the ridge. |
| `hard-bugs/conic-round-adds-volume/part` (5/5)<br>`tests/fixtures/conic-round-adds-volume` (5/5)<br>`tests/probe-parts/findings/conic-round-adds-volume/part` (5/5) | F5 fillet | — | — | TooBig. The section march on the oblique rim stops. The earlier conic adds material. |
| `tests/probe-parts/p09-oblique-rim` (5/5) | F5 fillet | — | — | TooBig. The section march on the oblique rim stops. The earlier conic adds material. |
| `hard-bugs/fillet-pivot-patch-fill-folds/part` (7/7) | F43 fillet | — | — | TooBig. The second Fillet reports a missing section. A quarter radius passes. |
| `tests/fixtures/fillet-ring-over-rounds` (9/9) | F9 fillet | — | — | TooBig. The march loses the section over earlier rounds. |
| `tests/fixtures/fillet-g2-fading-along-two-rounds-joint` (4/4) | F90 fillet | — | — | A used intersection branch ends in an uncertain region at a singular point. |
| `tests/fixtures/fill-ripples-on-strip-202022` (20/26)<br>*downloads* `F51-ripples-meowNURBS` (20/26) | F37 fillet | F35 knit | F15 mirror | Overflow at F37. Halving the radius changes the failure to NoCap. |
| `tests/fixtures/knit-solid-over-a-sliver-below-a-micron` (20/26) | F37 fillet | — | F15 mirror | Overflow at F37. Halving the radius changes the failure to NoCap. |
| `tests/fixtures/fillet-slot-rim-over-its-end-round-162146` (22/22) | F89 fillet | F40 fill | F6 deleteFace | Consumed. No selected piece survives an earlier blend step. Check F40 first. |

## Skin, Hollow, Draft and Lip (20 files)

| Files | Stop or result | First difference | Sheet count first differs | Finding |
|---|---|---|---|---|
| `tests/fixtures/thicken-walls-run-through-each-other` (3/3)<br>`tests/probe-parts/findings/thicken-walls-run-through-each-other/part` (3/3)<br>`tests/probe-parts/p18-pinched-u-thicken` (3/3) | F3 thicken | — | — | Thicken builds crossing Loops. The inward walls of the U overlap. |
| `bug-reports/2026-10-13-223551-mirror-missing-fillet/part` (15/19) | F31 thicken | F17 fill | — | EdgeLost. No offset branch returned for the tube and Fill. |
| `hard-bugs/thicken-back-past-fillet-radius/part` (17/17)<br>`tests/fixtures/thicken-past-fillet-rings-045833` (17/17) | F31 thicken | F17 fill | — | EdgeLost. No offset branch returned for the tube and Fill. |
| `tests/fixtures/thicken-ring-walls-of-a-tube-202400` (17/17)<br>*downloads* `TopologyTest` (17/17) | F31 thicken | F17 fill | — | EdgeLost. No offset branch returned for the tube and Fill. |
| `tests/fixtures/thicken-shell-with-a-fill-band-170522` (19/19) | F40 thicken | F4 surfaceExtrude | F31 surfaceExtrude | EdgeLost. No usable interior non-tangent sample on the Edge. |
| `tests/fixtures/fillet-closed-chain-across-a-mirror-seam-191538` (23/24)<br>*downloads* `GlueGunPart(2)` (23/23) | F41 thicken | F4 surfaceExtrude | F31 surfaceExtrude | SurfaceEnds. The offset fails its regularity check. Half thickness reaches EdgeLost. |
| `bug-reports/2026-10-18-173904-fillets-dead-slow-6-1s/part` (8/8) | F17 shell | — | — | Hollow cannot meet a stepped Vertex after the saved rollback at 6. The earlier kernel fails at 7. |
| `tests/fixtures/shell-lofted-handle-widened-133134` (23/44) | F28 shell | — | — | Hollow cannot join offset Edges at a Vertex on Loft and Fill. |
| `tests/fixtures/delete-fill-branch-round-222652` (6/11)<br>`tests/fixtures/fillet-counterbore-floor-sliver-222450` (6/10) | F20 shell | — | — | Hollow fails intersecting two Faces in a Boolean. Half thickness passes this step. |
| `tests/fixtures/draft-consumes-neighbour-seq-228` (6/6) | E3 draft | — | — | Draft leaves Loops crossing. A quarter angle passes this step. |
| `tests/fixtures/draft-consumes-neighbour-seq-336` (6/10) | E3 draft | — | — | Draft leaves Loops crossing. A quarter angle passes this step. |
| `tests/fixtures/grip-half-drafted-along-x` (45/45) | F69 draft | — | — | Draft makes two Face images cross. Both smaller angles fail. |
| `tests/real-parts/js-handle-left` (52/52) | F66 lip | — | — | Groove loses the positive span of an offset Edge. Smaller widths still collapse. |
| `tests/real-parts/js-handle-right` (45/45) | F48 lip | — | — | Groove loses the positive span of an offset Edge. Smaller widths still collapse. |

## Trims, Knit and PipeCut boundaries (11 files)

| Files | Stop or result | First difference | Sheet count first differs | Finding |
|---|---|---|---|---|
| `bug-reports/2026-10-18-205607-i-should-be-able-to-extend-this-surface/part` (10/10) | F36 trimSurface | — | F32 surfaceExtrude | Mutual Trim reaches Knit with disconnected fragments. |
| *downloads* `Loft Sample for Ref` (10/14) | F36 trimSurface | — | F32 surfaceExtrude | Mutual Trim reaches Knit with disconnected fragments. |
| `tests/fixtures/trim-loft-by-tangent-arcs-keeps-corners` (27/27) | F43 trimSurface | — | F6 surfaceExtrude | Each tool arc cuts its own corner. Keeping the chosen side of both eliminates both corners. |
| *downloads* `MeowLoftCircl(1)` (9/18)<br>*downloads* `MeowLoftCircl(2)` (9/18)<br>*downloads* `MeowLoftCircl(3)` (9/19)<br>*downloads* `MeowLoftCircl(4)` (9/18) | F22 trimSurface | — | F21 surfaceExtrude | NothingTrimmed. The cylindrical wall and end disc are already classified differently with one cutter. |
| *downloads* `MeowLoftCircl` (9/14) | F22 trimSurface | — | F21 surfaceExtrude | NothingTrimmed. The cylindrical wall and end disc are already classified differently with one cutter. |
| `tests/fixtures/knit-corner-off-an-edge-221519` (61/61) | F92 knit | — | F6 surfaceExtrude | Knit cannot settle an uncertain intersection of two Faces. |
| `tests/fixtures/fill-bumpy-strip-230416` (16/16) | F35 fill | — | F21 pipeCut | Fill has separate open chains after PipeCut. |
| *downloads* `F35-bumpy-meowNURBS` (16/16) | F35 fill | — | F21 pipeCut | Fill has separate open chains after PipeCut. |

## Fill and Freeform construction (10 files)

| Files | Stop or result | First difference | Sheet count first differs | Finding |
|---|---|---|---|---|
| `tests/fixtures/fill-band-between-scalloped-rims-200424` (8/8) | F10 fill | — | — | A boundary PCurve cannot be built on the fitted Surface. |
| `tests/fixtures/fill-chain-with-sliver-gaps-070406` (8/15)<br>`tests/fixtures/fill-chain-with-sliver-gaps-070612` (8/16) | F10 fill | — | — | The closed G0 chains reach construction of the band Surface, which fails with Folds. |
| `tests/fixtures/fill-end-a-hundredth-off-a-corner-221719` (65/65) | F99 fill | — | F6 surfaceExtrude | The Fill requires 0.01456 mm against a 0.001 mm bound. |
| `tests/fixtures/shell-fill-creased-at-rim-corners-045701` (7/8) | F7 fill | — | — | The Fill requires 0.02587 mm against a 0.001 mm bound. |
| *downloads* `MeowLoft(1)` (7/7) | F7 fill | — | — | The Fill requires 0.02587 mm against a 0.001 mm bound. |
| `tests/probe-parts/p02-lens-pocket` (5/5) | F5 deleteFace | — | — | The G2 grid folds during Delete Face with fill. |
| *downloads* `Check-With-Energy-Solver` (17/24) | F81 deleteFace | F66 deleteFace | — | The fitted plate fails acceptance after the change at F66. |
| `tests/fixtures/chamfer-slot-rim-mitres-160114` (19/22) | F56 freeform | F40 fill | F6 deleteFace | No Freeform chart. The box mapping fails after the change at F40. |
| `tests/real-parts/classa-rebuild-face` (5/8) | F5 freeform | — | — | Rebuild misses G1 on the shared Edge. |

## PipeCut, Extrude and Sweep construction (8 files)

| Files | Stop or result | First difference | Sheet count first differs | Finding |
|---|---|---|---|---|
| `hard-bugs/pipe-cut-folding-tube/saddle-pipe-cut` (5/5)<br>`tests/fixtures/pipe-cut-saddle-folding-pipe` (5/5) | F11 pipeCut | — | — | The pipe folds. Radius 8 mm exceeds local curvature radius 2.935 mm. |
| `tests/fixtures/fillet-thickened-fill-walls-210032` (6/9)<br>`tests/fixtures/thicken-ring-walls-of-a-pipe-cut-210533` (6/16) | F9 pipeCut | — | — | The pipe folds. Radius 11 mm exceeds local curvature radius 9.956 mm. |
| `tests/fixtures/fill-over-draft-band` (9/11) | F33 pipeCut | — | — | PipeCut cannot settle a Face intersection. Reducing the radius still fails. |
| *downloads* `Surf1` (8/8) | F13 pipeCut | — | — | A cut Curve coincides with a third Face along an interval. |
| `tests/fixtures/cut-through-surface-body-184002` (13/13) | F58 extrude | — | — | The Extrude Boolean cannot settle an uncertain intersection of two Faces. |
| `tests/fixtures/swept-cut-closed-path-175614` (13/13) | F23 sweep | — | F6 deleteFace | A closed path needs a mitre between an arc and a line. Only straight motions support it. |

## Translation and selection (12 files)

| Files | Stop or result | First difference | Sheet count first differs | Finding |
|---|---|---|---|---|
| `tests/real-parts/js-throttle-pinion` (6/9) | F6 axis | — | — | F7 needs the named axis of a cylindrical Face. The pattern builds on the corresponding line. |
| `tests/fixtures/shell-y-pipe-closed-by-fills-133239` (9/18) | F9 loft | — | — | Loft along a centre line has no translation. |
| `tests/probe-parts/p14-loft-s-centre-line` (5/6) | F5 loft | — | — | Loft along a centre line has no translation. |
| `tests/real-parts/classa-loft-y-pipe` (9/17) | F9 loft | — | — | Loft along a centre line has no translation. |
| `tests/probe-parts/p15-horn-sweep-guides` (5/5) | F5 sweep | — | — | Stretch along Sweep guides has no translation. |
| `tests/real-parts/classa-sweep-guides` (8/10) | F8 sweep | — | — | Stretch along Sweep guides has no translation. |
| `tests/fixtures/fill-old-part-curvature-at-an-edge-174455` (66/75) | F115 sketch3d | — | F6 surfaceExtrude | Converted entity e6 misses its endpoint by 0.000153 mm. |
| `bug-reports/2026-10-19-195134-extend-surface/part` (11/13) | F43 fill | — | — | The named Face does not resolve. The nearest one-Face Edge lies 2.744 mm away. |
| `tests/fixtures/delete-fill-thicken-wall-204945` (8/11) | F11 pipeCut | — | — | Neither split Face resolves. The nearest two-Face Edge lies 142.878 mm away. |
| `tests/fixtures/extend-fillet-ring` (14/17)<br>`tests/fixtures/thicken-boss-sheet-nearly-tangent` (14/17) | F69 fillet | F66 deleteFace | — | The F66 rim condition misses part of the selection. The F69 pick is 0.532 mm off. |
| *downloads* `PolygonShit` (9/11) | F13 fill | F9 extend | — | The rim pick lies on an interior Edge after Extend and Trim. |

## Complete histories (11 files)

| Files | Stop or result | First difference | Sheet count first differs | Finding |
|---|---|---|---|---|
| `bug-reports/2026-10-18-171239-add-an-auto-trim-option-to-create-a-soli/part` (21/21) | 7.905 % | F24 extend | — | F24 Extend adds far too much sheet area. |
| `hard-bugs/fill-tangent-cap-over-scalloped-rim/ring-to-circle` (10/10) | 10.026 % | F9 fill | — | F9 Fill leaves too little sheet area. |
| `tests/fixtures/fill-dome-extended-band-212431` (7/7) | 51.626 % | F15 extend | — | F15 Extend differs before F17 Fill. |
| `tests/fixtures/fill-band-rounded-square-to-round` (8/8)<br>*downloads* `MeowLoft` (8/8) | 1.663 % | F7 fill | — | F7 band Fill encloses too little volume. |
| `tests/fixtures/fillet-thickened-fill-tube` (8/8)<br>*downloads* `Bug-Fillets-on-any-edge-takes-ages` (8/8) | 1.125 % | F11 thicken | — | F9 Trim changes the area within tolerance. F11 Thicken exceeds the tighter volume tolerance. |
| `tests/probe-parts/p20a-propeller` (9/9) | 1.915 % | F8 cpattern | — | F7 Loft changes one blade. F8 repeats the error five times. |
| `tests/real-parts/classa-freeform` (6/6) | 1.090 % | F3 freeform | — | F3 Freeform changes the volume before Hollow. |
| `tests/fixtures/ellipse-cut-touching-a-revolution-apex-104751` (7/7) | measurement abort | F153 fillet | — | Mass analysis cannot find a free meridian after F153 Fillet. |
| `tests/fixtures/fillet-globe-rim-through-the-poles-large-101922` (3/3) | measurement abort | F9 fillet | — | Mass analysis sees crossing Loops after F9 Fillet. |
