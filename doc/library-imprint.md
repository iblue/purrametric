# IMPRINT queries of sketch regions

Part of the goal [library-goal.md](library-goal.md), block IMPRINT queries. Alongside: [library-bodies.md](library-bodies.md) (wrong number of bodies, there "Open" 1 on overlapping lines).

## Goal

A query `makeQuery(id + "F0.imprint", "IMPRINT", FACE, …)` names faces of the imprint of a sketch via imprint edges (`IMPRINT`, `EDGE`, `derivedFrom` an entity or an edge of the model) with a sense ±1 and vertices (`INTERSECT` of two sources, possibly with `OD(k)`). The translator translates it structurally into regions of the kernel sketch (`Builder::imprint_region`, `ImprintEdge::bounds`, `Builder::runs_against_face` in `kernel/crates/testing/src/translator.rs`), never via positions or special rules for individual parts.

## Principle

**The query is a filter over the imprint faces of CADFS:** it names every face that lies next to each of its edges, on their side and between their vertices – one, several or none. The imprint faces are the regions of the sketch; if the sketch lies on a face of the model, its edges are imprinted too and split and close the regions. Outside of that (beyond the edges of the face, on a construction or base plane outside all regions) there is no face.

**The side of an edge is read in the direction CADFS gives the piece:** the direction of the entity; if the piece lies on an edge of the face, the direction of that edge, because CADFS keeps the edge of the face there. This direction follows from the construction of the edge: a cap edge runs like its entity, a rail between two sides of the same sweep against the motion. If an edge has several constructions (faces that a Boolean united, e.g. cap edge of one extrude and rail of the other), its direction is known only if all agree, not by the order in which they are checked.

**A piece on which several entities of the sketch lie is an edge of the earliest of them:** the one with the smallest name whose curve carries the arrangement (step 4 of the regions); for entities of one kind (lines, circles, arcs) that is the earliest in the program. A query of a later entity names no face at this piece. A projected edge of the face that lies on the piece takes it away from no entity.

**The translator applies the filter to the regions of the kernel and is unsupported exactly where something it does not know could change the result.**

## What a sketch imprints

**The imprint faces of a sketch S are the faces of the planar arrangement of its entities and the edges of the face on which it lies.** These include:

1. the entities of S that are not construction geometry;
2. the edges of the face on which S lies: for a face of the model its edges; for an imprint face or region of another sketch T (`makeQuery(T.imprint, "IMPRINT", FACE, …)`, `qSketchRegion(T)`) its edges, i.e. the pieces of the entities of T and of the edges that T itself imprints, on its boundary; a construction or base plane has none.

**An edge of a face is a piece of its boundary.** A piece next to which no face lies as boundary is not an imprint edge: construction geometry, a line outside every face and a bridge (a piece in the interior of a region that bounds no area). A query that looks for a face only there names none.

**An edge that comes from the face of S is the same edge as the one it comes from:** a query names it via `derivedFrom` the edge of T (`makeQuery(T.imprint, "IMPRINT", EDGE, …)`) or the edge of the model; its reading direction is that of this edge (see Principle), and a feature made from regions of S names the faces it makes from it via the entity of T it comes from (`OSD([sQuery(T, …)])`).

The kernel carries this as follows: a region of a sketch stands in a projection (`Convert`, also `Offset` and `Intersection`) for its edges, the pieces of its loops, as a face stands for its edges; the translator gives the sketch S the projection of the face on which it lies. A projection of an entity stands in the queries for the entity (`entity_origins` in the translator, as the projection of an edge already stands for the entities from which its faces are swept).

| Face of S | Edge of the query | Piece in the kernel | Reading direction |
|---|---|---|---|
| base or construction plane | entity of S | segment of a loop of a region | entity |
| face of the model | entity of S | segment | edge of the face below, otherwise entity |
| face of the model | edge of the model | projection of the edge | edge |
| region of T | entity of S | segment | edge of T below (entity of T or edge of the face of T), otherwise entity |
| region of T | imprint edge of T | projection of the piece of T | edge of T |
| region of T | edge of the model that T imprints | projection of the projection in T | edge |
| any | construction entity | – | names no face |
| any | bridge in a region | – | names no face |
| any | piece outside every face | – | names no face |

Before: a sketch on a region of another sketch got only the edges of the face of the model below both (or none), and a query of an imprint edge of the other sketch was unsupported (`imprint of model geometry`); a query of a construction entity, a bridge or a piece outside every face was unsupported (`an imprint edge that bounds no region`).

## Origin of the reading direction

| Edge of the face below the piece | Reading direction (`Reading`) |
|---|---|
| none | that of the entity (source, for circles with the direction from the original sketches) – `Own` |
| cap edge (side and start/end) whose entities have the same source direction | that of the entities, measured on the curve of the edge in the kernel – `Inherited` |
| rail between two sides of the same sweep | against the motion – `Inherited` |
| edge with both constructions, which agree | this one – `Inherited` |
| cap edge whose entities have different source directions (circles from the original sketches), or constructions that do not agree | unknown – `Unknown` |
| edge without a sweep (Boolean intersection of different features, blend, hole, loft, wall of a hollow …) | that of the entity, for lack of a construction – `Unconstructed` |

The last row is not a derived direction but the previous behavior: the translator does not derive the direction of such edges in CADFS. Whether it is known is not decided on the individual part (see "Open").

## Cases

By the number of regions that lie next to all edges of the query (`Beside`):

| Regions | what is unknown | Result |
|---|---|---|
| one | – | it |
| one | the side along an edge of unknown direction (`Beside::Unread`) | it: the query was made for a face next to the piece |
| one | a vertex that the sketch does not have | it: the vertex only distinguishes |
| several | – | all |
| several | a vertex that the sketch does not have | none: the vertex would have distinguished them |
| several | the side along an edge of unknown direction | unsupported (`an imprint edge on an edge of the face whose direction is unknown`) |
| none | – | none (query for a face the sketch no longer has) |
| none | the edges of the face that the translator could not imprint (`Imprint::Unknown`: a face that does not resolve to a face of the model or regions of a sketch, or whose edges have no projection) | unsupported (`a region closed by the face of the sketch`) |
| none | the reading direction of a piece on an edge without a sweep (`Unconstructed`) | unsupported (`a region closed by the face of the sketch`) |

New compared with the previous status: "no region on the side" means, on an imprinted face and on a construction plane, that the query names nothing (before: unsupported across the board for every sketch on a face or plane); the directions of edges of united faces are determined from their constructions (before, united faces stayed excluded); an edge whose constructions contradict each other counts as unknown (before decided by the order of the check "rail before cap"), likewise a cap edge whose entities have different source directions (before unsupported); a piece under several entities belongs to the earliest (before any could name it).

## Findings that are not built

### Order of intersections (`OD(k)`)

221 parts (195 + 26) name an imprint edge via the order of the intersections of two entities, where this order decides the regions. Observed: each part was built with each of the first six orders and compared with the reference.

- Prepared: 104 parts are correct under at least one order, 117 under none. 44 parts with exactly one pair of two intersections have exactly one correct order (unique label).
- No geometric order explains these 44: along the first entity (kernel parameter) 21 of 44, along the second 19, along the circle from every start angle (in steps of 5°) and in both directions at most 15 of 22 or 22 of 31, lexicographically by sketch coordinates (x, y) 28 or (y, x) 31, by world coordinates in every order of axes and every sign at most 30 of 44. Whether an intersection is an end point does not explain it either (30 of the 44 are pure crossings).
- Both runs together: 47 parts have a unique label in both runs, for 13 of them the runs contradict each other. Example 00034012: the same circle (counterclockwise in the original sketches, as in the prepared program), the same line, the same query `OD(0)` – the prepared reference takes the lower intersection, the original one the upper.

Conclusion: the order is not a function of the geometry of the program. The same program with the same directions gives different orders in the two references; it is an inner order of CADFS that changed between the creation of the models and the generation of the prepared references. A rule that explains both runs does not exist. The parts stay unsupported.

### Coinciding sources

If a line lies on an earlier line of the same sketch and an imprint query names the later one, it names no face in the prepared reference (00080756, 00067951, 00036976), in the original one the face next to the shared piece. A scan of all 10,000 programs finds 263 programs with overlapping lines that an imprint edge names. Measured before the decision:

| Rule | prepared correct | original correct |
|---|---|---|
| every source names the shared piece (`d6c8383f5`) | 65 | 124 |
| only the earliest source whose curve carries the arrangement | 133 | 54 |

Programs, sketches and the order of the entities are the same in both runs; only the references differ. **Decision (coordinator, 11-22): the second rule is built**, see Principle. Reason: the goal is the prepared run. Its references are the result of CADFS for exactly the prepared programs that the translator reads. The references of the original models come from the unprepared models, whose order and history of the entities the preparation loses; a rule read from the program can only explain the prepared references. The losses in the original run are the known consequence of this lost information, not cases for rules of their own; they are under "Measurements".

### Who names a shared piece: candidates

The search was for a rule that also explains the counterexamples of the earliest source (00710981, 00711062). Result: there is no rule readable from the program that explains all cases; the earliest source stays the best and remains built.

**Measurement.** A scan of all 10,000 programs finds 1213 programs with a line that lies wholly or partly on another line of the same sketch (no construction geometry); in 344 of them an imprint query names one of the two (the earlier E or the later L, `derivedFrom` an `IMPRINT` edge). Each of these programs was built with four global rules for the shared piece P, binary against binary on the same parts, in both runs:

| Rule: P names … | prepared correct | original correct |
|---|---|---|
| the earliest entity (built) | 186 | 91 |
| no entity | 157 | 85 |
| every entity | 95 | 180 |
| the latest entity | 78 | 181 |
| for each program the best of the four (upper bound) | 195 | – |

From the rules under which a program is correct, one observation follows per queried pair: E names P, E does not name P, L names P, L does not name P (prepared 322 observations in 123 programs, original 350 in 120). Measured on these, observations explained / not explained:

| Candidate | prepared | original |
|---|---|---|
| order in the program, earliest names P | 311 / 11 | 65 / 285 |
| order of the names as strings | 283 / 39 | 92 / 258 |
| order of a hash table of the names | 184 / 138 | – |
| the longer entity names P | 254 / 68 | 59 / 291 |
| the shorter entity names P | 95 / 227 | 278 / 72 |
| the entity that lies wholly on P (tie: earliest / latest / every) | 101 / 221, 61 / 261, 73 / 249 | 274 / 76, 292 / 58, 308 / 42 |
| same direction: earliest, opposite: latest / every | 177 / 145, 213 / 109 | 150 / 200, 180 / 170 |
| no entity names P | 240 / 82 | 24 / 326 |
| every entity names P | 82 / 240 | 326 / 24 |

The order in the program explains the prepared run almost entirely: a later line never names the shared piece (230 observations, exception 00710981), the earlier one almost always. The order of the names and a hash order are ruled out (the hash order is at chance level). In the original run the later one almost always names the piece and the earlier one mostly too.

**The exceptions of the prepared run** (eight programs, correct only with another rule): the earlier E does not name its piece under the later L in 00017467, 00333466, 00711062, 00736806, 00887872 (L lies wholly on E) and 00562968, 00643030 (partial overlap); the later one names it in 00710981 (`E11.MirrorCS` covers `E5` exactly). No property of the two entities separates them from the cases in which E names its piece (36 observations with L wholly on E): pairs of the same shape behave oppositely.

| Program | E, L | Shape | E names P |
|---|---|---|---|
| 00017467 | `E4`, `E6` | L at the start of E, same direction, at the end of L a line starts that leaves E, E on the outer boundary | no |
| 00702748 | `E0.left`, `E5.left` | likewise | yes |
| 00573988 | `E0.bottom`, `E1.bottom` | likewise | yes |
| 00887872 | `E0.bottom`, `E1.bottom` | side of a closed rectangle in the interior of the side of another, same direction | no |
| 00778205 | `E0.right`, `E1.right` | likewise | yes |

This rules out as a rule: direction, position of the common ends, length, kind and names of the entities, whole or partial overlap and copies of a mirror or pattern. The scan of the connections gave one candidate: in seven of the eight observations in which E is silent, L is connected with its neighbor in the program (end of L is the start of the next entity or start of L the end of the previous, a drawn polyline), in none of the 36 in which E names. Built for the measurement: "if a connected later line lies wholly on the earliest, no entity names the piece". Prepared +4 (00017467, 00333466, 00711062, 00736806), −1 (00971951: `E1` wholly on `E0`, connected with `E2`, both queried, the reference extrudes the region at the shared piece); original 91 → 95. **Not built:** the condition would be a further case distinction in the decision about the shared piece, justified by four parts, with a counterexample, and without a known mechanism why the neighborhood in the program counts in CADFS. It does not explain 00887872, 00562968, 00643030 and 00710981 either.

**What remains.** Of the 344 programs, 149 are correct under none of the four rules: 112 with the same result under all four (40 `an imprint edge named by the order of intersections`, 21 `FeatureFailed`, 22 with wrong volume or wrong number of bodies, 29 with scattered reasons), 37 with a result that changes with the rule but is right under none (a mixture per piece or a further reason; not broken down). The about 100 parts that [library-bodies.md](library-bodies.md) and [library-volumes.md](library-volumes.md) assign to overlapping lines are thus mostly not cases of the rule for the shared piece: a different choice of who names it makes at most the eight exceptions correct.

### Bridges are not edges

Built and measured first was the reading that a bridge (a piece in the interior of a region that bounds no area) is an edge of its region on both sides (`Region::bridges` in the kernel). Of 31 parts whose queries name a bridge or a piece without a region, 9 are correct with it, 14 with "a bridge names no face": the reading as an edge makes 00199013 (correct so far; the bridge lies on a later line at the same time), 00486068, 00627841, 00774601 and 00863248 wrong, and no part needs it (00456287 and 00703236 are correct in both readings). Built is therefore: a bridge is not an imprint edge.

## Open

- **Walls of a hollow.** An edge between a face and the wall of a hollow (`Offset` of a face) is not an edge of a sweep but one the hollow creates. Reading it as a rail or cap edge of the face whose offset the wall is (status `6dee0060b`) made 00247639 wrong (edge of a side with the wall of another side of the same extrude, read as rail) and 00609052 right (edge of a cap with the wall of a side, read as cap edge). Two cases with opposite results carry no rule; the reading is withdrawn, such edges are edges without a sweep. 00609052 is thus unsupported again (`a region closed by the face of the sketch`).
- **Identical duplicates.** Of 15 programs in which a later line exactly covers an earlier one (drawn the same way or opposite) and a query names the later one, 14 confirm the rule of the earliest source; 00710981 contradicts it (`E11.MirrorCS` covers `E5` in the same direction, the reference extrudes the region that the query of `E11.MirrorCS` names). Neither the direction nor the order of the ids as strings explains this: the order of the ids contradicts in four programs that become correct with the rule (00198819, 00618622, 00630901, 00676373). 00710981 remains the one regression of the prepared run. Measured with the other exceptions of the earliest source under "Who names a shared piece: candidates": no rule explains them.
- **Edges without a sweep.** Their direction in CADFS is unknown. If it is treated as unknown (`Unknown` instead of `Unconstructed`), prepared 3 and original 5 more parts become correct, but in both runs 5 parts correct so far (00297916, 00408250, 00439991, 00719594, 00743159: pieces on intersection edges of two features with regions on both sides) become unsupported – they are correct today only because the direction of the entity happens to be that of CADFS. Built is the previous behavior; a rule for the direction of such edges is missing.
- **Cap edges of united faces whose entities run opposite.** The direction is measured on the curve of the edge in the kernel, which after the union follows the curve of one of the entities (that of the older body). A geometric check whether all entities run the same way along the edge (otherwise unknown) makes 9 parts correct so far unsupported (among others 00284508, 00417151, 00677248, 00729307, 00841331): CADFS gives the united edge the direction of the older edge there. The hypothesis "a united edge runs like the edge of the body into which it is united" is neither built nor checked; built is the previous measuring on the curve of the kernel.
- **Imprint missing** (`a region closed by the face of the sketch`): faces that do not resolve to a face.
- **Imprint of model geometry** (35 after the imprint of regions): edges of the model that do not lie on the face of the sketch. Three kinds: the query of the edge names nothing in the kernel (16, e.g. `COPY` or `CAP_EDGE` of a feature whose edge the kernel names differently); it names an edge of another face in the same plane (8, e.g. 00193605: the cap of an extrude of neighboring regions is one face in CADFS, the `CAP_FACE` of the sketch names one of several in the kernel); the face of the sketch could not be imprinted (4). These are questions of the faces and edges of the model, not of the imprint.
- A sketch on `qSketchRegion(T)` with a filter imprints the pieces of the regions into which the face of T splits the regions of T; whether the face of CADFS is the unsplit region is not checked.
- Four parts previously unsupported now fail with `a region: qUnion` (00528446, 00783628, 00877147 from the group "closed by the face", 00994825 previously `face query qUnion`): their queries name no region, the reference has a face there; the cause is not investigated.

## Measurements

### Imprint of the face on which a sketch lies

Against main `a17a41faf`, both runs, binary against binary on the same parts. Groups by the first reason on main; plus all programs with a sketch on an imprint face or region of another sketch whose own imprint faces a query names (161, of which 71 correct in the last full run). Correct before → after.

| Set | Parts | prepared | original |
|---|---|---|---|
| `imprint of model geometry makeQuery IMPRINT` | 55 | 0 → 13 (35 remain with the same reason) | 0 → 12 (35 remain) |
| `an imprint edge that bounds no region` | 24 | 0 → 13 (the reason disappears) | 0 → 10 |
| `a region: qUnion` | 17 | 0 → 2 | 0 → 2 |
| `a region closed by the face of the sketch` | 26 (original 23) | 0 → 0 | 0 → 0 |
| sketches on regions of another sketch (scan, without the groups) | 132 | 72 → 83 | 59 → 72 |
| all of the above together | 252 | 72 → 111 (+39, 0 regressions) | 60 → 96 (+36, 0 regressions) |
| groups and samples of the previous step (884, 300, 1519) without the above | 2457 | 2152 → 2152 (0 regressions) | of which the second sample (1481): 1481 → 1481 |
| all other parts correct in the last full run with imprint queries of a sketch on a face | 465 | 465 → 465 | – |

Of the 35 remaining `imprint of model geometry`, all are sketches on faces of the model (see "Open"); the 26 `closed by the face` are pieces on edges without a sweep or faces that the translator cannot imprint.

### Earliest source, hollow edges without a sweep

Against main `6dee0060b`, both runs; against main `a94e1202e` after the merge the same differences (groups and sample prepared 396 → 465, original 445 → 375, all parts correct in the report +00247639, −00710981). Groups and sample as below (884 parts), plus all 7756 parts that are correct in the report of the prepared run, and the 1519 parts of the second sample in the original run.

| Set | prepared | original |
|---|---|---|
| groups and sample (884) | 394 → 463 (+71, −2: 00609052, 00710981) | 444 → 374 (−70) |
| of which overlapping lines (262) | 69 → 139 | 127 → 58 |
| all parts correct in the report (7756) | 7755 → 7755 (+00247639, −00710981) | – |
| second sample (1519) | – | 1519 → 1519 |

The losses of the original run are the known consequence of the information the preparation loses (see "Coinciding sources"), not cases for rules of their own. Except for 00609052 (hollow edges, see "Open") they follow from the rule of the earliest source: 00024747, 00030537, 00067951, 00076476, 00077974, 00080439, 00080756, 00091320, 00095315, 00103681, 00114643, 00126918, 00165475, 00198819, 00199497, 00214365, 00249543, 00257572, 00275507, 00301391, 00307354, 00319081, 00320097, 00349308, 00364778, 00384923, 00405817, 00427570, 00449080, 00450518, 00484555, 00489479, 00496847, 00511359, 00525752, 00537680, 00541138, 00550102, 00551518, 00566916, 00591452, 00607187, 00615329, 00618622, 00628070, 00630901, 00631338, 00643483, 00675602, 00676373, 00686492, 00699942, 00710981, 00719986, 00735000, 00749404, 00772922, 00783553, 00803840, 00821514, 00845207, 00855901, 00917443, 00934883, 00966682, 00966994, 00968253, 00996037, 00998775.

### Filter, reading direction, constructions

Status `64ac839bf` (main), the binary of this status against the binary of main on the same parts, both runs. Groups by the first reason on main (union of the parts of both runs); correct before → after.

| Group | Parts | prepared | original |
|---|---|---|---|
| `an imprint edge named by the order of intersections` | 195 | 0 → 0 | 0 → 0 |
| `… of many intersections` | 26 | 0 → 0 | 0 → 0 |
| `a region closed by the face of the sketch` | 80 | 0 → 34 | 12 → 26 |
| `imprint of model geometry makeQuery IMPRINT` | 53 | 1 → 1 | 1 → 1 |
| `an imprint edge that bounds no region` | 18 | 0 → 0 | 0 → 0 |
| overlapping lines with imprint query (scan) | 263 | 65 → 69 | 123 → 127 |
| sample, correct on main in both runs (of which 200 with imprint queries of a sketch on a face) | 300 | 299 → 299 | 299 → 299 |
| all other parts correct on main in both runs with imprint queries of a sketch on a face or plane, plus 300 more | 1519 | 1519 → 1519 | 1519 → 1519 |

Over all 884 parts of the groups and the first sample: prepared 360 → 394 correct (+34, 0 regressions), original 430 → 444 (+14, 0 regressions). In the group "closed by the face", 22 (prepared) and 19 (original) stay unsupported with the same reason: sketches whose face the translator cannot imprint, and pieces on edges without a sweep.
