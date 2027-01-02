# Review of the architecture

A review of the decisions that shape the whole project, made on 2026-12-26 on `abebf5865`. It proposes; nothing in it is decided or built. This is its second version: the first one rested mostly on reading, and its main proposals have since been tested on real failures, real parts and instrumented builds. [Several did not hold](#proposals-that-did-not-hold). What was measured and what was not stands [at the end](#what-this-review-rests-on).

## Goal

A list of the decisions that have to be revised so that Purrametric is

1. **fast:** 30 ms or less per operation,
2. **correct:** it never builds wrong geometry,
3. **robust:** it builds what can be built and refuses only what cannot,
4. **maintainable:** easy to work on and to extend.

## Principle

**A decision is revised when it forces work that no single fix can remove.** A bug, a slow function or a missing case is not in this list. A decision is, if it makes every new case a special case, makes a class of right results impossible, or puts a floor under the time.

**A proposal needs evidence and a way to fail.** Each one names what supports it, its first step, and, where it is large, the result at which it is dropped.

## The three questions asked

| Question | Answer |
|---|---|
| Are there too many Surface types? | No. Twelve types in a closed enum are right, and one is missing: a Surface of revolution. What is wrong is the contract of about 50 hand-derived methods per type. See [decision 9](#9-every-surface-type-derives-its-whole-contract-by-hand). |
| Is it right that every Surface is C2? | No. It divides Faces that are one Face, and it is already not true of lofts, guided lofts and offsets. The invariant should be G1 inside a Face, with the curvature jumping only at joints the Surface reports. See [decision 7](#7-every-nurbs-is-c2-and-every-surface-is-unbounded). |
| Is React the right choice? | Yes, but not because it is off the path of a drag. It is on it, and costs 5 to 8 ms per move, the same for small and large parts. The viewer behind it is the problem. See [decision 6](#6-the-viewer-rebuilds-the-whole-view-for-every-change). |

## Where the project stands against the goals

**Fast: reached for everyday features, missed by hard ones.** The first version showed only the part tests, which collect hard cases. Native release build, 16 threads available, of which the library parts use one:

| | Everyday: 394 parts of the library | Hard: a quarter of the part tests |
|---|---|---|
| Features measured | 2,278 | 2,227 |
| Median | 0.2 ms | 0.2 ms |
| 90th percentile | 1.8 ms | 30 ms |
| 99th percentile | 19 ms | not evaluated |
| Over 30 ms | 0.5 % | 10 % |
| Fillet over 30 ms | 3 % of 120 | 34 % of 326 |
| Hollow over 30 ms | 1 of 18 | 58 % of 36 |

An edit recomputes every feature after it. A whole rebuild of a library part with 10 to 19 features takes 7 ms in the median and more than 30 ms in 11 % of 55 parts. Of the part tests with ten features or more, 75 % take longer than 30 ms.

**Correct: the weakest promise, because nobody looks where the check does not look.** The kernel builds solids that run through themselves and reports volumes that are wrong by up to 9 % ([defects](#defects-found-on-the-way)). Neither shows in the tests: over all 1,507 solids of the part tests no volume contradicts its mesh, and none encloses space twice. The tests do not hold such shapes.

**Robust: good on finished parts, weaker on edits.** Of the 10,000 parts of the library 8,657 are correct today and 377 fail in a feature: 201 in blends, 52 in offsets, 38 in Booleans. Random edits of 317 of these parts give another picture, since a finished part only holds features that once succeeded:

| Edit | Tried | Built | Frequent reasons for a refusal |
|---|---|---|---|
| Move Face | 634 | 85 % | only blends selected (justified), `EdgeLost`, `LoopsPass` |
| Fillet | 630 | 85 % | the Edge is smooth (justified), `TooBig`, `Unclosed` |
| Hollow | 634 | 69 %; 49 % with walls of 10 to 31 % of the size | `SurfaceEnds`, no room for walls (often justified), `Collapses`, `EdgeLost` |
| One dimension changed by up to 30 % | 717 | 97 % | no contact, a lost reference |

How many of the refusals are justified was not decided part by part.

**Maintainable: the layers hold, the feedback does not.** Since the last recorded run of the library 185 parts became correct and 36 stopped being so, and nobody noticed the 36. About 99,000 lines without tests lie in files named after blends, chamfers and fillets, and the commit that added the feature Lip touched 122 files.

## Decisions to revise

In the order of their effect. The columns name the goals each one serves.

| # | Decision today | Revise to | Fast | Correct | Robust | Maintainable |
|---|---|---|---|---|---|---|
| 1 | The check at the end compares pairs of objects and knows nothing of the operation | It also asks each object against itself, and takes over what the operation decided | ✔ | ✔ | | |
| 2 | A file holds its features and nothing about their result | The file holds the version of the kernel, a signature per feature and the last result | | ✔ | ✔ | ✔ |
| 3 | Progress is a comparison of volumes, run by hand | Shapes are compared, before landing, on parts and on edits of them | | ✔ | ✔ | ✔ |
| 4 | An edit computes every later feature from the start, up to the first failure | Go on after a failure; later features ask only about changed Faces | ✔ | | ✔ | |
| 5 | Each step proves again what the step before it knew | A construction hands on what it implies | ✔ | | | |
| 6 | The viewer rebuilds the whole view for every change | It writes only what changed | ✔ | | | |
| 7 | Every NURBS is C2, every Surface is unbounded | G1 with reported joints; nobody asks for more of a Surface than the result needs | ✔ | ✔ | ✔ | |
| 8 | Offsets and blends plan the final topology and patch the exceptions | Rules for a Face of width 0 and for ends; the union of an offset with itself as an experiment | | ✔ | ✔ | ✔ |
| 9 | Every Surface type derives about 50 methods by hand | A small core per type, a type for revolutions | ✔ | ✔ | | ✔ |
| 10 | The browser build ends on a panic and is not the one measured | Recovery from a bug, a budget for the shipped target, SIMD | ✔ | | ✔ | |
| 11 | Nothing is shown before everything is proven | A preview first, the proof before it is committed | ✔ | | | |
| 12 | An import succeeds as a whole or not at all | A result per solid and per Face, with a report | | | ✔ | |
| 13 | A change touches too many places | Budgets instead of counters per part, tables as data, one description per feature | | | | ✔ |

### 1. The check compares pairs and knows nothing of the operation

**Today.** The check at the end of a feature asks whether two *different* Edges cross and whether two *different* Faces meet. An Edge or a Face against itself is no pair, so it is not asked. The offset does the same.

**What it costs in correctness.** The answer depends on how the boundary is divided and not on the shape. A slotted ring is drawn as one closed spline and extruded, and its wall is moved by more than half of the slot: the solid runs through itself, the check accepts it, and the display panics. The same ring drawn as two splines is refused. A tube along a helix gives a solid that is even displayed and encloses 4 % of its volume twice. [The document of the check](self-contact.md#what-is-not-found) lists the Face that cuts itself as not found; the Edge is not listed.

**What it costs in time.** The check takes 24 % of the time of the part tests. More than half of that asks Edges against Faces, and 9 of 843,808 questions about contacts found one. The operation often knows the answer: it has just cut these Faces against each other or proven them apart.

**Revise to.** Each Edge and each Face is asked against itself; where its tangents or normals stay within a half turn, the answer is free. The operation hands the check the pairs of Faces it has decided, pieces of a Face inherit them, and the check asks only the rest.

**First step.** The question of an Edge against itself. The search for it exists for Curves (`self_crossings` in `geometric-algorithms`) and is not used by the check.

**Beside it, a control that shares nothing with the kernel.** The part tests compare the volume with that of the mesh, and count along rays how often the mesh encloses a point. For this review both were done by scripts of a few dozen lines, and they found both defects.

### 2. A file knows nothing about its result

**Today.** A file holds the features. When it is opened, everything is computed again by whatever kernel is installed. It has a version of its format, but none of the kernel, and no trace of what was built when it was saved.

**What it costs.** A new kernel changes old parts, and nobody is told. Part tests of old commits, built with the kernel of today:

| Saved | Built then | Other volume, area or counts, or no longer built |
|---|---|---|
| 3 weeks earlier | 662 | 21 (3 %) |
| 5 weeks earlier | 534 | 23 (4 %) |

Many of these are intended corrections, and everyday parts will be affected less often. But the user cannot tell one from the other, and whoever manufactures from the file must be able to.

**Revise to.** The file also stores the version of the kernel, a signature per feature (volume, area, counts) and the last result. An old part opens at once and as it was. It is computed again when it is edited or on request, and a difference is reported with its feature.

**First step.** The version and the signatures. They are small, need no format for Bodies, and already make every silent change visible. This comes before the other revisions, because those will change results.

**Risk.** A stored Body needs a format that stays readable for years. That part can wait; the signatures cannot.

### 3. Progress is a comparison of volumes, run by hand

**Today.** The library counts a part as correct if volume, area and centroid agree with the reference to 1 %. The run is started by hand, was last recorded on 2026-11-22, and is not part of the gate. Part tests store their geometry as snapshots that are approved in place.

**What it costs.**

- *Losses stay unseen.* Of the 36 parts lost since then, nine were lost by one commit, the rework of the 3D Fillet of 2026-12-18. This, and not the order of the strategies in a blend, is how a fix for one part breaks others.
- *Correct does not mean the same shape.* The stricter `library audit` was run on 600 random parts that count as correct: 17 of the 596 it could compare have another shape, by up to 1.4 mm. In at least one of them the reference is at fault, and in several the cause is open.
- *Edits are not measured.* The library holds the last state of parts that once succeeded. What a user tries on the way there is not in it.

**Revise to.** A fixed sample of the library, a few hundred parts, is compared by shape before every landing, and every part that gets worse is named. The whole library runs regularly on its own. A fixed set of edits of these parts (move a Face, round an Edge, hollow, change a dimension) is counted beside it.

**First step.** The comparison of outcomes before landing, and the nine parts back. A few hundred library parts take less than a minute to build.

### 4. An edit computes every later feature from the start

**Today.** `Part::regenerate` computes from the changed feature to the rollback marker and keeps nothing of the earlier results. The first feature that fails ends the build.

**What it costs.** *Speed:* the edited feature itself is 6 to 9 % of what is computed again. *Robustness:* one failed feature takes everything behind it from the user. That happens less often than expected: of 717 changed dimensions 24 made a feature fail, and in 15 of these cases later features were lost.

**What does not help.** A graph of dependencies per Body, which the first version proposed as the largest gain in speed. Nearly all features of a part work on one Body, so 94 % of the time on library parts remains; with a graph per Face it is 85 %. Keeping answers of intersections across an edit saves 7 to 9 %.

**Revise to.** A later feature is *applied to a changed Body*: it keeps which pairs of Faces met and what was proven about them, and asks only about pairs with a changed Face. That needs Faces that keep their identity across a rebuild. A failed feature passes its input on, is marked, and the later ones are computed.

**First step.** Going on after a failure. For the rest a measurement first: the share of the questions of a rebuild that concern a changed Face. It bounds the gain, and nobody knows it yet. If it is not below half, the idea is dropped.

### 5. Each step proves again what the step before it knew

**Today.** Conditions are proven from the finished geometry, on purpose. The difference that makes the walls of a hollowed solid says so in its module: each condition is proven "from the geometry of the faces".

**What it costs.** In 49 of 166 Hollows a general Boolean compared 6,185 pairs of a Face that stays and an offset Face. None of them met, which the distance of the offset implies. That is 27 % of the time of all Hollows. One such pair took 3.9 s of a feature of 9.4 s: the unbounded Surfaces meet outside the Faces, and those branches are traced and dropped. Over all features, pairs without a result take 13 % of the time. In fitted blends about a third of the time of the fits goes into ranges that a longer fit covers.

**Revise to.** An operation returns, with its Bodies, what it knows about them: which pairs of Faces are apart and which meet, and where. The next step takes that as given. The full check in the tests goes on asking everything and guards the statements.

**First step.** Hollow. The rule that an offset stays away from the Faces that remain has to be shown for every way the offset is built; that none of 6,185 pairs met supports it and does not prove it. Beside it, an intersection does not trace a branch that lies outside both Faces.

**What it does not bring.** With the check and all pairs without a result for free, 40 % of the time would go, but the features over 30 ms would only fall from 1,744 to 1,232 of 11,053. The rest are single questions that are needed and too dear.

### 6. The viewer rebuilds the whole view for every change

**Today.** The kernel sends only the Faces that changed. The viewer then copies the corners of all Faces of the view into one buffer and uploads it.

**What it costs.** With six changed Faces, before the upload itself:

| Faces × triangles each | Assembling | To upload |
|---|---|---|
| 50 × 32 | 1 ms | 0.4 MB |
| 900 × 32 | 8 ms | 7 MB |
| 2,000 × 32 | 26 ms | 15 MB |
| 2,000 × 98 | 62 ms | 46 MB |

From about 2,000 Faces this alone uses up the 30 ms, and nothing in the kernel can win it back. React adds 5 to 8 ms per move, because the views reach the viewer through an effect of a component (`useViewerState`).

**Revise to.** One buffer with places per Face, into which only changed Faces are written. Such a pool exists for the cages of subdivision surfaces (`triangle-pool.ts`). Views and highlights go from the store to the viewer by a subscription, without React.

### 7. Every NURBS is C2, and every Surface is unbounded

**Today.** An inner knot has at most the multiplicity degree − 2; a Surface with other knots has its Faces divided there. Every Curve and Surface goes on beyond its data.

**What the C2 rule costs.** One imported file has 364 Faces and becomes 1,654 ([C1 splines](c1-splines.md)). Subdivision surfaces pay as well: their neighbouring patches are C1 in the same parameters almost everywhere, so a box of 3 × 3 × 3 could have 6 Faces instead of 54 (counted, not built). The promise is not kept either: lofts, guided lofts and offsets have joints at which the curvature jumps, so some code handles joints while other code relies on there being none.

**Revise to.** What [the proposal](c1-splines.md) says. Its stage 2, the bounds of the derivatives across a joint, comes first and is worth doing even if the rest is refused: a wrong bound means an intersection is missed without a message.

**What the unbounded rule costs.** An operation can ask for more of a Surface than its result needs, and then fails where nothing is needed. Hollow demands the offset over the whole box of the old Face (`Needed::of`), also where a cone has its apex and the new Face does not reach. An experiment that asks analytic Surfaces only where they are defined made seven more parts of the library correct and none worse. [Other failures of this kind](nurbs-extension.md) come up far from their cause.

**Revise to.** A Surface has a domain in which it is regular. Whoever needs more asks for an extension and gets a Surface with a larger domain, or the reason why there is none.

**First step.** The needed region in Hollow, for the seven parts.

### 8. Offsets and blends plan the final topology and patch the exceptions

**Today.** Hollow, Thicken, Draft, Move Face and the blends predict which Faces, Edges and Vertices the result has and place geometry on them. Where the prediction fails there is a special construction, and what none of them covers is refused.

**What the failures are.** The first version proposed one cure for all, to build the raw boundary and keep what its winding number selects. The failures of the library say otherwise. All 52 offsets that fail in Hollow were compared with their references:

| Hollow | Parts | What helps |
|---|---|---|
| The offset is asked for where nobody needs it | 7 | [decision 7](#7-every-nurbs-is-c2-and-every-surface-is-unbounded), measured |
| Regions thinner than two walls | 15 | the union with itself |
| Rounds with a radius below the wall, which vanish | 9 | taking the round out first |
| A radius of curvature below the wall in a part of the Face | 8 | dividing the Face there, then the union with itself |
| Not established | 13 | |

200 of the 201 failing blends were tried again with other sizes:

| Blend builds | Parts | What it says |
|---|---|---|
| with the size changed by 0.1 % | 30 | two bands meet exactly, and the Face between them has width 0 |
| with a smaller size only | 98 | bands may overtake each other; the union with itself could help at most 75 of them |
| not even at a fifth of the size | 72 | the end, the corner or the crease is not solved |

The groups are judged from the shapes, except the first of Hollow.

**Revise to.** Three things, each with its own evidence: a rule for a Face of width 0, which vanishes and lets its neighbours meet (30 blends); a construction for ends and corners instead of more special cases (72 blends); and the union of an offset with itself for thin regions.

**First step for the union.** A prototype for the 15 thin Hollows. It needs three things that do not exist: the intersection of a Face with itself, a selection by winding number instead of inside and outside, and Edges with more than two Lanes inside the arrangement. If it does not build most of the 15, it is dropped.

### 9. Every Surface type derives its whole contract by hand

**Today.** `SurfaceEval` has about 50 methods: values, derivatives, cones, boxes, bounds up to the fifth derivative, pieces, singularities. Each of the twelve types implements them by hand.

**The number of types is right.** The closed enum lets the compiler find every place a new type must be handled, the analytic types give closed forms, and the procedural types keep the exact definition. Merging all into NURBS would lose the axis of a cylinder and the accuracy of an offset.

**What the contract costs.** A bound derived by hand that is too small makes an intersection go missing without a message, and each new type brings about 50 such chances. And a type is missing: the revolution of a spline is stored as a NURBS, so it loses its axis. The dearest single question found in this review, 3.9 s, concerns such a Surface.

**Revise to.** A type gives its value and derivatives on numbers and on ranges, its joints and its singularities; boxes, cones and bounds come from the same formula once for all types. A type may still give a tighter bound by hand, tested against the generic one.

**First step.** The Surface of revolution, written with the small core from the beginning. Evaluation and bounds are about 40 % of the time in the profiles, so wider or slower bounds are paid almost in full. If the revolution is more than twice as slow as a type written by hand, the hot methods stay by hand.

### 10. The browser build ends on a panic and is not the one measured

**Today.** In the browser the kernel runs with one thread, without SIMD, and a panic ends the session. The documented times are those of a native build with 16 threads.

**What it costs.** A bug that the native build catches at the feature takes the session from a user of the browser: the worker starts again and rebuilds the part. Three different edits of ordinary shapes did that during this review. The code is slower by a factor of about 1.5 with the same number of threads. The missing threads matter less than the first version said: below 30 ms they bring nothing natively either.

**Revise to.** In this order: a second worker that holds the last good state, so that a panic or a stop costs one request; a budget for the browser build in the gate; SIMD for ranges and polynomials, which are about 30 % of the time, so that is its ceiling. Unwinding from a panic and threads need a nightly compiler for the shipped product; that is a decision of its own.

### 11. Nothing is shown before everything is proven

**Today.** A request computes geometry, check and mesh and answers once. A newer preview replaces only one that still waits.

**What it costs.** While a value is dragged, the picture is as old as the slowest step. For two kinds of features no tuning reaches 30 ms: the offset alone takes 28 ms in the median of the Hollows of the part tests and 654 ms at the 90th percentile, and a curvature-continuous fillet with a fitted strip needs seconds of proof, 44 ms for a single contact in the slowest one.

**Revise to.** A newer preview stops the running one. The fit is shown as a preview, marked as unproven, and can never be committed; the proof runs before the feature is. A coarse mesh of the changed Faces comes before the fine one, which helps everyday parts most: there mesh and views are 31 % of the work of opening.

**First step.** Stopping previews in the desktop app, where the kernel can already stop a request.

### 12. An import succeeds as a whole or not at all

**Today.** A STEP file is read completely or refused, and its text is read again at every rebuild. Files with placed parts are refused.

**What it costs.** In a file with three solids, one Vertex moved by 0.02 mm loses all three; 0.005 mm is healed. The library shows it from another side: ten of the 52 references of the failing Hollows cannot be read, so repairing those parts would not even be counted.

**Revise to.** A Body per solid that can be read; a solid with a Face that cannot becomes a sheet with a report of what is missing and where. Placed parts become components. The imported Body is stored ([decision 2](#2-a-file-knows-nothing-about-its-result)).

### 13. A change touches too many places

**Today, and what it costs:**

- *Snapshots of work counters.* The part tests store how much work each feature did. An improvement of a basic algorithm changes up to 530 of them at a time, and each is approved. Such approvals no longer tell a good change from a bad one.
- *Case tables in prose.* `doc/` has about 690,000 words. A table there and the code that decides can drift apart, and nothing notices.
- *A feature lives in every layer.* "extrude" occurs in more than 130 files outside of tests. The forms are not the problem: simple ones have 125 to 150 lines, because fields are shared.
- *One central store.* `app-store.ts` has 2,667 lines and holds every flow of the application.

**Revise to.** Counters as a budget per kind of feature over all part tests, and snapshots only of the geometry. A case table that decides something stands in the code as data, and the document is generated from it. One description per feature (parameters, references, units, limits) generates the protocol, the file and the checks of the input. The store is divided along its flows.

**First step.** The counters: every other item of this list would run into them.

## Smaller points

Each is confined to one place and does not wait for the rest.

| Point | Evidence | Remedy |
|---|---|---|
| Two constants disagree: the Boolean joins points up to 2·10⁻⁵ mm apart, the check refuses Edges below 10⁻⁴ mm | Both Edges for which the library fails lie between them; an open report shows fillets refused for the same kind of Edge | Decide in the place where points are grouped; `knit_gap.rs` already collapses an Edge within a bound |
| The document is stored in `localStorage` after every change | From 5.3 MB the browser refuses it, and only the log of requests says so; 8 ms per MB on the main thread | The database of the browser, with a message on failure |
| The rank analysis of a sketch is dense | Changing a dimension takes 32 ms at 150 connected lines and 18.7 s at 800; 99 % of the known sketches have at most 22 entities | A sparse factorization, when large sketches matter |
| Moving a component computes the boxes of all sub-assemblies again | 530 to 630 ms for 889 parts, 92 % of the samples in `solve_mates` | A cache; the worktree for joint collisions has one |
| A Shell stores no list of its Faces | Costs only parts with many Bodies; computed, not measured | The list in chunks, when such parts matter |

## Proposals that did not hold

The first version of this review made them. They stand here so that nobody makes them again without new evidence.

| Proposal | What the test showed |
|---|---|
| A graph of dependencies is the largest gain in speed | 6 % per Body and 15 % per Face on library parts |
| Healing short Edges at the end of a feature makes many parts build | None of the library: with that check off, the two parts it concerns fail later |
| The chain of strategies makes blends expensive and fragile | 98.3 % of the 4,783 blends in the library come from the first attempt. The special cases sit inside one attempt, in tracing and sewing |
| Stored proofs for the tolerance of Edges make the check cheap | At most 16.5 % of the check, 4 % of the time; the dear part is how Faces meet |
| Cells inside operations repair the failures `NotManifold` | The blends among them are bands that meet across a thin wall. For the Booleans at least 7 of 14 results are manifold, so the refusal has another cause |
| Blends already use the arrangement for their sheet | They sew with a table of their own. The comment in `arrangement/mod.rs` says otherwise and is wrong |
| Hot code is flat, so no single place helps | It is flat by function and not by question: 1 % of the cuts take 69 % of the time of all cuts |

## Decisions to keep

| Decision | Why it stays |
|---|---|
| React for the interface | Its cost per move does not grow with the part. Only the path of the views moves out of it. |
| WebGL 2, one draw call per view, a viewer of its own | What is slow is how the buffer is filled, not how it is drawn. |
| Rust, one crate per layer, the order enforced by a test | It holds after 4,200 commits. |
| Immutable Worlds in persistent arenas | Undo and going back after a failure are free. Copying and allocating are under 10 % of the time, so another layout is not worth its price. |
| Closed enums for Surfaces and Curves | See decision 9. |
| Names as the identity of Faces and Edges | Of 298 parts with one Extrude made 2 % longer, one lost a reference, and it failed visibly. |
| Comparisons with three answers and named tolerances | The concept is right; the smaller points name two constants that contradict each other. |
| Deterministic arithmetic | The browser build and the native one gave the same bytes for all 46 parts compared. |
| Search by enclosures that are proven | It is what "never wrong" rests on. |
| Manifold Bodies as the promise at the end of a feature | Everything the user does with a Body relies on it. |
| The exact conversion of subdivision surfaces | Only the grouping of the patches changes, with decision 7. |
| One definition with many poses in assemblies | The reply for 889 parts takes under 2 ms. |
| One system for a whole sketch, solved for the closest solution | The solve is fast; only the analysis around it is not. |

## Order

1. **First what protects the rest:** the two defects below; the outcomes of the library before landing, and the nine lost parts (3); the version and the signatures in the file (2); an Edge and a Face against themselves (1); budgets instead of counters (13).
2. **Then the small steps with a measured gain:** the needed region of Hollow (7), the pairs an offset excludes (5), the buffer of the viewer (6), going on after a failure (4), the two constants, the second worker in the browser (10).
3. **Then the rules that most failures wait for:** Faces of width 0, then ends and corners of blends (8). Beside them the bounds across joints (7) and the Surface of revolution (9).
4. **Experiments, each with its limit:** the union of an offset with itself (8), and features that ask only about changed Faces (4).

## Defects found on the way

They are bugs and not decisions, but they show what decisions 1 and 3 are about. Both have a report with part files under `bug-reports/`, which is not in git.

**A solid that runs through itself is accepted.** Move Face and Hollow to the outside, on a Face or an Edge that meets itself after the offset (decision 1). The display then panics, or shows a Body that encloses space twice.

**A round on the rim of a partly turned spherical shell.** For a ball of radius 44.91 mm turned by 270° and hollowed by 5 mm, the volume the kernel reports is wrong by −9.1 % to +2.0 %, depending on the radius of the round, and for some radii the display panics. The exact volume follows from the cross-section by hand. Where the part can be displayed, the mesh agrees with it, and there the error reaches −2.9 %; for the −9.1 % there is no mesh to compare with. In all the cases found a rim runs through a pole of the sphere. Where the integral goes wrong was not traced.

**Parts of the library that were correct before the rework of the 3D Fillet** (`ddc97f899`) and are not since: 00934626, 00114575, 00423240, 00483344, 00539430, 00650776, 00290063, 00557666 and 00222175. Whether some are justified refusals was not checked.

**Parts that the needed region of Hollow would bring:** 00003888, 00213824, 00217062, 00228768, 00290225, 00436867 and 00441506.

## What this review rests on

**Measured** on 2026-12-26 on the development machine (Ryzen 7 5800X, 16 threads), release builds of `abebf5865`:

- *Times per feature.* `pm-testing run --json --jobs 1` on 394 library parts that count as correct, and on every fourth part test, each with nothing else running. The 394 are part of a random sample and mostly small: five of them have 20 features or more.
- *Shares of the time.* An instrumented copy of the kernel on one thread over all part tests (11,053 features) and 120 library parts, and 17 profiles. The machine had other load, so the shares are firm and the times are not.
- *The library.* `library run` over all 10,000 parts, `library audit` on 600 random ones, and the 36 lost parts on four older commits.
- *Edits.* 1,898 random edits on 317 library parts and 717 changed dimensions on 239, in the browser build run by Node.
- *Shapes.* All 1,507 solids of the part tests as meshes with a chord of 0.05 mm: the volume against that of the kernel, and the winding number along 250 random rays per solid. A penetration smaller than the mesh resolves, or missed by all rays, is not found. One solid shows 0.06 %, which is within the accuracy of its mesh.
- *Files, viewer, assemblies, sketches, STEP.* Probes for this review. The viewer was timed in Node without the upload to the graphics card, and React without layout and painting.

**Judged from the shape and not tested:** the groups of failing Hollows and blends in decision 8, except the seven parts. "Builds" in the table of the blends means that the feature passes, not that its shape was compared.

**Counted** with `grep`, `wc` and `git log`: lines, files, words, commits. They give the size and not an exact number.

**Taken from documents** and not checked again: the 364 and 1,654 Faces and the 530 changed snapshots.

**Not examined:** drawing on the graphics card and whole frames in a browser, the start-up time in a browser, files of other systems beyond one damaged Vertex, and sketches with many dependent constraints. Apart from the experiment for the needed region of Hollow, none of the proposals was built.
