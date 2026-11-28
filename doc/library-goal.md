# Goal: 9000 correct parts in CADFS 10000

## Goal

The library run over 10,000 parts of the prepared programs (`cargo run --release -p pm-testing -- library run --data <data> --limit 10000`, report `kernel/library/report.md`) builds at least 9000 parts correctly. Status at the start (2026-11-22, `5997914a`): 6242 correct, 3335 Unsupported, 194 FeatureFailed, 136 Built, 59 TranslationFailed, 26 ReferenceFailed, 6 Bug, 2 Invalid.

## Principle

Every operation of CADFS becomes the feature of the kernel that does the same; if it is missing, the kernel gets the feature (with protocol, file and UI, like every feature), not the translator an emulation. Every query is translated structurally, never via positions or via special rules for individual parts. Progress is measured on the run: every step runs over the 10,000 parts, is recorded with 0 regressions and committed.

The report names only the first reason per part. Behind each block there can be more; the numbers are upper bounds of what a block brings.

## Blocks (first reason, parts)

Full run on `a94e1202e`: 8210 correct (one regression, 00247639, at the IMPRINT branch). After that on main: kinks in splines from STEP (~+46), domain of the extrude, switch of the circular pattern, sketch on regions (+24). Before that since 8089 (`d6c14cfdc`): axis of the revolve from circle, arc or surface of revolution (+34 measured), elliptical arcs from the initial guess (+16), seam of the curve intersections over more than one period (6 bugs gone, +2).

| Block | Parts | Kind | Who |
|---|---|---|---|
| IMPRINT queries (order of intersections ~224 not derivable, model geometry in the imprint 55, edge without region 19, bridges, line on an earlier line) | ~350 | translator, naming; rule, cases and findings in [library-imprint.md](library-imprint.md) | branch IMPRINT: edges of the face read by their construction (+34) |
| wrong volume (`Built`, volume 91, area 10) | 101 | groups in [library-volumes.md](library-volumes.md); most are imprint queries (line on an earlier line 37, first extrude 10), loft 10 | branch volume: an extrude has one direction (+18) |
| wrong number of bodies (`Built`) | 74 | groups in [library-bodies.md](library-bodies.md); touching in an edge and copies that touch nothing, built (+10 in the samples); counter-evidence 00555008 open | branch bodies |
| reference not readable (knots of multiplicity p − 1 across and in curves 53, area sensitivity 13 + 24 Invalid, fit) | ~140 | STEP reader, analysis | branch references |
| fillet/chamfer (Unclosed 51, TooBig 35, NoCap 29, NotManifold 27, …) | ~200 | kernel, blend | open (the design notes) |
| hollow (SurfaceEnds 41, VertexSplits 12, Collapses 11) | ~64 | kernel: self-union of the raw offset | open ([hollow.md](hollow.md)) |
| sweep (PathCorner, TooShort, UnsupportedPath) | ~50 | kernel | open ([sweep.md](sweep.md)) |
| `SWEPT_EDGE` with entities the program does not have | 47 | not translatable without guessing | – |
| projection of a spline into a sketch (`ProjectionUnsupported`) | 17 | kernel: entity with a fixed curve in the sketch | open |
| uniform scaling (`transform SCALE_UNIFORMLY`) | 23 | kernel: similarity for topology and PCurves ([transform.md](transform.md), section 6) | branch scaling: built except for blends, 16 of the 20 parts correct; blend open |
| `cPoint`, loft to a point, pattern of faces, `loft startCondition` | ~75 | kernel features; principle and cases of the ends of the loft in [loft-ends.md](loft-ends.md) | branch loft: loft to a point (`loft point section` 20 of 23 correct); conditions at the ends open; branch construction point: `cPoint` built ([construction-point.md](construction-point.md)), 11 of the 21 parts correct; rest open |
| offset of an end at an object (`hasOffset` 11, `hasSecondDirectionOffset` 1), extrude oblique to the plane (6) | 18 | kernel feature: offset at the end, direction of the extrude ([extrude-start-draft.md](extrude-start-draft.md), sections 7 and 8) | branch extrude (result see there) |
| queries that name nothing (`CAP_FACE`, `COPY`, `CAP_EDGE`, `SWEPT_FACE`, `MERGE`, …) | ~100 | translator, per case | open |
| sketch on a region of another sketch: imprint of the region boundary missing (`a region: qUnion` 16, rest of `a region closed by the face of the sketch`) | ~40 | translator, imprint; rule in [library-imprint.md](library-imprint.md) ("What a sketch imprints") | branch imprint of the face: projection of the region, bridges and construction geometry name no face (+39 on the groups); remaining `imprint of model geometry` 35 (edges of other faces of the model) |
| sweep along edges of bodies (`sweep path makeQuery CAP_EDGE` 11) | 11 | kernel: frame of a path without a sketch normal | open ([sweep.md](sweep.md)) |
| edges of the caps of a loft (`MID_CAP_EDGE` of `opLoft`, `capPos` is the index of the section) | 11 | translator, [loft-ends.md](loft-ends.md) | branch loft: 5 of 11 correct, the rest at other blocks |
| true dependency on an intersection point (`INTERSECT` with `OD`) | ~12 | order of the intersections, not derivable | – |

## Way of working

- Branches work in worktrees on one block each, with the full gate, and commit on their branch; merging into main happens after a green gate and a run without regressions.
- Translator code of a block lives in a submodule of its own of `translator/`, so that branches touch only in the dispatcher `Builder::call`.
- Every wakeup (hourly at xx:23) checks the status: branches, runs, report, and continues with the next open block.

## History

- 11-22: start at 6242.
- Variables of the part (`assignVariable`), `surfaceEntities` for solids: 6409.
- IMPRINT faces as planes, model edges in the imprint, nested unions: 6693.
- Faces of the model as profile: 6882. Surfaces (sheets built, comparison of the sheets with the reference open): 6884. TDD for one object: 6896.
- IMPRINT face query as a filter over all matching regions, transform feature: 7018.
- Shell (hollow), splines, sheets in the comparison, TDD pieces, start offset and draft for the extrude, intersection point of curves at the closest approach: 7693. Original models 6542; their run needs `--jobs 4`, more workers together exceed 6 GB.
- Faces of the model as sections of a loft, B-splines from STEP without clamping or period clamped over their range, sweep with mitre at corners and paths from several sketches, hollow with regularized offset: 7756. Original models 6587.
- Text in sketches ([sketch-text.md](sketch-text.md)), seeds of mirror and pattern as tools ([library-bodies.md](library-bodies.md)), conic fillet ([conic-fillet.md](conic-fillet.md)), search on surfaces without a closed inverse over their defined range: 8089. Original models 6627 with one regression (00555008, mirror ADD with two seeds: one body instead of two), therefore not recorded.
- Axis of the revolve from circle, arc and surface of revolution, elliptical arcs from the initial guess, seam of the curve intersections, `TWEAK_EDGE`, body query of a loft, domain of the extrude, sketch on regions, an extrude has one direction (branch volume), kinks in splines from STEP in every direction (branch references), edges of the face by their construction and the earliest of coinciding sources (branch IMPRINT): 8379. An exception to the rule of the earliest source, 00710981, is in [library-imprint.md](library-imprint.md). Original models 7257 (+670, mostly kinks) with 90 regressions: 70 are the consequences of the rule of the earliest source listed there, 00555008 the counter-evidence in [library-bodies.md](library-bodies.md), 17 more are correct in the prepared run (the references of the two runs contradict each other, the goal is the prepared one), 3 are not correct in either run (00418760, 00463619, 00463204).
- Offset of the end and direction for the extrude, surface loft, blends at the saddle, imprint of the boundary of face or region: 8435. Original models 7305, one regression (00188847, timeout under the load of several processes).
- Quadrature with the sum as the bound of its error, touching via edge and point and copies without touching as bodies, point as a section of a loft and `MID_CAP_EDGE`: 8508 (binary of `e08abcc12`). Merged after that, not yet measured: construction points (+11) and uniform scaling (+16) from their branch, `6639d378a`. The run of the original models was aborted for the restart of the machine. Open at the abort: branches for bugs and timeouts and for queries that name nothing (their worktrees `branch-a2ef36e0824e89aa0` and `branch-a4ceb4a122e34d939` with unfinished work).

Not reachable in the prepared programs: `skEllipticalArc` (34), whose programs carry no geometry (`{}`). `skText` is reachable: position, direction and height of a text are in the initial guess of its sketch (`skSetInitialGuess`), see [sketch-text.md](sketch-text.md); of the 363 parts, 282 are correct with that.
