# Speed of opening a part

## Goal

Opening the 741 part tests of commit `9b7a606ac` takes 1160 ms on the development machine (native release build, 16 threads), or 100 times fewer instructions than the first measurement: 11.3 G instead of 1132.7 G. The parts are not changed.

## Principle

Do less work for the same result. A change that only makes the kernel faster leaves every reply of `pm-testing open` identical, byte for byte. A change that gives other results, a new rule or a cache that lives longer than one operation is a design decision: it is written down and signed off before it is built. No tolerance is loosened and no check is removed to gain speed. Progress is measured in instructions (`perf stat`), which do not depend on the load of the machine.

## Where it stands

The goal is not met and cannot be met by this principle.

- Meshing the result for display is about a quarter of all instructions, about 180 G. That alone is 16 times the whole budget.
- The times of the requests sum to about 46 s. Spread perfectly over 16 threads they would still be 3 s, and the machine has 8 cores.
- The profile is flat: no single function is more than a small share, so there is no one thing whose removal changes the order of magnitude.

All decisions below together are estimated to give a factor of two to three, far from 100.

## Open points

### Design decisions

The savings are estimates from the profiles, as instructions of the whole run at the time of the estimate, partly before the changes that are in now. Several overlap, with each other and with those changes.

| Idea | What it changes | Estimated saving |
|---|---|---|
| Decide that two faces that only touch along their ring (a blend against its sphere or torus) do not coincide, before sampling | A new rule for coincidence | up to 65 G |
| Keep each face's layout in the parameter plane with the World | Who owns the cache and what invalidates it | 30 to 40 G |
| Show a coarser first mesh and refine on demand | Replies change | about 15 % of the run |
| Give a blend march the Newton budget of an intersection march | One reply changes (`fillet/round-over-a-hole-keeping-its-rim`) | 30 G (measured) |
| Find the end of a blend's cross sections from where the march stopped | Another algorithm; results change in their bits | 20 to 30 G |
| Skip the contact probe where a ray clearly crosses an edge | Results can change at kinks | about 25 G |
| Mixed derivative bounds from one difference table | Rounding changes, so bounds change | 2 to 3 % |
| A persistent thread pool, and parallel phases in the regeneration | Needs `unsafe` or a dependency; saves time, not instructions | the regeneration runs almost on one thread |

Decided and built:

- **Classify points against monotone pieces of the curves, with the general intersection only near tangency** (2026-12-06, `line_crossing.rs`).
- **Answers that live longer than one operation** (signed off on 2026-12-23): within one build of a part a feature hands what it kept to the feature after it, see "Questions asked once" below. Nothing is kept beyond the build.

### Build settings

Measured before the changes below, with identical replies; both take about 20 minutes to build on a loaded machine. Both are set now for the native kernel on `x86_64-unknown-linux-gnu` (see the second part of this document).

| Setting | Instructions saved |
|---|---|
| Link-time optimization and one codegen unit | 4 % |
| The same with `-C target-cpu=native`, which binds the binary to this processor | 14 % |

Profile-guided optimization is not measured; it needs the `llvm-tools` component.

### No decision needed

| Work | Estimated saving |
|---|---|
| Reuse the surface projector across calls of `inverse_at` (`create.rs`) | 7 to 9 G |
| `Patch::normal_coefficients` writes into a buffer of the caller instead of returning 26 KB | 4 to 5 G |
| Cut a Bernstein segment in place after its extraction | 3 to 4 G |

### Checks that run less often

The principle says no check is removed. Two now run on fewer inputs, because the work that held them is only done where it can change the result; whether they should run as before is open.

- A sample of a face coincidence that cannot change the answer is not classified, so an inconsistent face is not reported at such a sample.
- A prepared projection asserts that its span boxes are not empty only where it computes them.

### Found on the way

- Tessellating `bugs/apple-under-a-cone-united-with-a-slab-beside-its-axis` at a chord of 0.5 mm raises a bug (`strip_ends` in `pm-analysis`); chords of 0.25 mm and finer work. The UI asks for coarse chords while dragging. Not fixed.
- The probes of a Curve against a sweep use the general projection in `OntoSurface`. Repeated point projections in `surface_distance::project_repeatedly` keep the cross-section search of `project` for sweeps. They share the span boxes and grid evaluations only where `project` uses the general projection over the given range.

### Moving the end of a hollow guided loft

In `bugs/extending-the-slot-end-of-a-hollow-guided-loft`, the first skin fails to locate an Edge of the inner wall after the 62 mm move. The [containment test for the caps](local-face-operations.md#the-solid-taken-by-its-features) then compares the extended outer solid with the original. Its Vertices at x = 195 mm lie beyond the original box, which ends at about x = 134.46 mm. That proves the difference is nonempty without intersecting the two lofts.

When an intersection is needed, every sample across a strip of tangency projects onto the same Surface over the same widened parameter range. Sharing the preparation for the life of the strip reduced the Surface evaluations in the most expensive intersection of these lofts from 22,511,698 to 814,168 with the same 120,042 Newton solves.

Opening this part once with `pm-testing open` in the native development profile on one thread took 962.2 billion user-space instructions before either change, 62.0 billion with shared projections and 9.63 billion with both changes. The replies were byte-identical, including the failure and the Body that remains. The replies for all 975 existing parts also matched byte for byte.

The [construction of a sharp Edge](hollow.md#edges-from-their-neighborhood) still needs an interior point to start tracing. For the inner Edge at the slot end, `MeetingPoint::beside_feet` finds a point in each of the two end planes and returns `NotConverged` in all three interior planes. Two successive moves of 31 mm on the same Face build a solid, as do moves of 50 mm and 12 mm. Both results have 10 Faces, 24 Edges, 16 Vertices, one through hole and a volume of 107,469.984 mm³ to the nearest 0.001 mm³. The failure in a single move therefore gives no bound on how far that Face can go.

### Turning the end of a hollow shell

In the [hollow shell](../kernel/parts/bugs/report-132750-move-the-end-of-a-hollow-shell.test.toml), the barrel Surface meets the inner round in the opening for the grip. Subdivision of the full Surfaces cannot prove separation. Where it leaves a possible crossing, [the search](../kernel/crates/geometric-algorithms/src/enclosed_surface.rs) reuses the subdivision trees and asks whether the whole parameter rectangle of a node lies outside the trimmed Face. Each answer is valid for one pair of Faces and its tolerance. An undecided rectangle stays in the search.

For Move Face 2 at −34°, this reduced Face intersections from seven to three and subdivision pairs from 47,930 to 2,528. Classifications rose from 23 to 270. The Body snapshot stayed identical.

For the preview measurement, open the part on the native development server and alternate −33° and −34° three times in the same session, keeping the 2 mm shift, 0.0625 mm chord tolerance and 0.2 radian angle. Measure each request through receipt of the complete binary reply on localhost. The median for −34° fell from 2,957.9 ms to 563.1 ms compared with `2e7f2254d`. The lengths and checksums of all six replies matched.

## How to measure

In `kernel/`, with `<names>` the 741 tests (the part tests of commit `9b7a606ac`):

```sh
cargo build --release -p pm-testing --bin pm-testing
perf stat -e instructions:u -- target/release/pm-testing open --runs 1 <names>
target/release/pm-testing open --runs 1 --json <names> > open.json   # the checksums of the replies, to compare builds
```

## Measurements and history

2026-12-05 and 2026-12-06, Ryzen 7 5800X, WSL2.

| State | Instructions |
|---|---|
| First measurement (`main` at `88188535f`) | 1132.7 G |
| `main` at `055f5bd27` | 1087.5 G |
| Tessellation, bounds, NURBS evaluation, blend | 801.3 G |
| Curve boxes, copies and allocations, surface bounds | 684.9 G |
| Face coincidence, face layout, point in face, loop areas, feature check, blend sewing and cross sections | 643.1 G |
| Goal | 11.3 G |

All replies are identical between `055f5bd27` and the last state, and so are the results of all part tests and tests of intersections. The last step does less work than the snapshots of 530 tests allowed; they are approved. The time of the requests, on a loaded machine and so only indicative, went from 68 s to 46 s.

# Speed of building all parts

## Goal

Building the 741 part tests side by side (read the file, regenerate every feature; no checks, no meshing) with `pm-testing build --jobs 16` takes 1160 ms on the development machine (native release build). Every part is built to the accuracy of the kernel; results need not be bit identical, but they must agree within the tolerances of the part tests.

## Principle

Do less work for the same result, and let the cores that are free do the rest. A result may change in the last digits (a different start for Newton's method, a product of ranges by the signs of its factors instead of all four corners), never in its outcome, its counts (faces, edges, vertices) or its volume, area, centre and box beyond 1e-6 (relative, the centre and box relative to the diagonal). No cache added here outlives the surface it belongs to or, for the answers of a feature, the feature after it; the one older cache that crosses parts (the recent flattenings) is one per part in `build`, so that a measurement of all parts is the sum of their own work. A speculative phase takes its answers in the order of the questions and asks again where a question changed, so that its result is the one of asking one after the other.

## Where it stands

The goal is not met: 1160 ms is 3.5 times less than the baseline of 4.1 s, and the kernel now builds the parts in 2.0 s.

| Measure (741 parts) | Before | After |
|---|---|---|
| Wall time, `build --jobs 16`, quiet machine | 4.06 to 4.2 s | 1.99 to 2.09 s |
| Instructions, `build --jobs 1` | 420.4 G | 203.8 G |
| Cycles, `build --jobs 1` | 184.4 G | 85.9 G |
| Sum of the part times, at 16 threads / on one thread | | 31.5 s / 18.7 s |

The wall time is bound by the total work: all 16 threads are busy for the whole run (the last thread ends 20 to 90 ms after the mean of the threads), and a thread that shares its core with another runs about 1.7 times slower than alone (the sum of the part times at 16 threads against one thread). A further halving needs half the work again.

The 741 part tests give the same outcomes, counts and sizes (worst relative differences: volume 1.9e-9, area 3.4e-8, centre 6.0e-8 and box 8.5e-8 of the diagonal). The work counters of 220 snapshots fell by more than the corridor allows and are approved (33 M curve and 17 M surface evaluations fewer in all); a few counters rose by a few thousand, within the corridor. The recorded steps of five blend walkthrough stops differ in the last digits and in the residuals of Newton's iterations and are approved.

Of the first 10,000 parts of the CADFS library (every k-th of the sorted list; 9,998 without the two that run out of time before and after), the outcomes of all but two are the same; of those two, one raised a bug before (`Internal.Check`, now `ReferenceFailed`) and one (`Internal.Inconsistent`, now `Operation.Boolean.Unresolved`). The sum of the part times, four parts side by side on the same quiet machine, fell from 985 s to 786 s (median 14 to 10 ms, 99th percentile 1.53 to 1.12 s). One part is slower: 00259640 fails with an unresolved Boolean in 0.5 s before and 1.9 s now, because the pairs of faces behind the failing one are asked at the same time as it, and some of them are expensive; asking them one after the other would also make the parts that do not fail slower. The two parts that run out of time (00142557, 00206384) grow to about 6 GiB before they are stopped, now as before, so that a run over the library with 4 parts side by side under a limit of 6 GiB is stopped now and then by the limit.

## What was built

- **One pool.** The parts of a run, and the phases inside each (the pairs of faces of the arrangement table, the faces of a check, the stations of the fill), share one pool of the process, so that no processor idles while a part has work: as the threads that run out of parts end, the phases of the parts still running call others in their place. Every phase asks all its questions at once and takes the answers in order. An item of a phase records into no recording of the thread that runs it. The parts start in the order of two estimates known before building (number of features, size of the file), which brings the tail down from 450 ms to 20 to 90 ms. `mimalloc` is the allocator of `pm-testing`.
- **Questions asked once.** A surface keeps the enclosures and approximations of the pieces it was asked for, with room for all pieces of a large fill (the searches go through them again and again, so a memo that holds a part of them answers few), a NURBS curve the boxes over the ranges it was asked for, a feature the answers of the intersections it asked, of surfaces and of edges with surfaces (at most 2,048 of each), and the definitions of the surfaces it made, and hands them to the next feature, which keeps on what it asks for itself, so that the answers of two features are held and no more ([`HandedOn`](../kernel/crates/cache/src/lib.rs)); a surface made again is a handle of the equal one made before, with all that the searches keep with it, a face its lane index; blend sewing asks once per pair of supports and takes the largest edge tolerance of a face once; the check after a feature repeats an edge only where what its check reads has changed.
- **Questions not asked.** Whether a rectangle of parameters lies beside a face asks of each side only whether a lane comes near it, which the ends of the pieces of the lane mostly tell, not where; An edge against an edge does not classify the meetings at their end vertices; the probes for a face coincidence at its ring, the curve walk of events at a rim, and the search for places on a sliver of a patch ask less; the blend finds the end of its cross sections from the solutions the march made, and starts a section between two known ones from their cubic interpolant.
- **Arithmetic.** The product and the quotient of two ranges take two corners named by the signs; sums and products of ranges round both ends at once in the lanes of one vector, each step computed from the bits instead of chosen by a comparison (which way a number rounds is as good as random, so a branch on it is guessed wrong half the time); the hot loops over the coefficients of a patch (normals, cuts, values) run for the bicubic and the biquintic patch with their sizes and weights as constants, for which the compiler unrolls them; a buffer is as long as its case, not as the largest one ([`with_places`](../kernel/crates/numerics/src/places.rs)); the largest of many lengths takes one square root; the cone of the normals keeps the length of each coefficient instead of taking its root three times; the range of a scalar product over a cone is one evaluation for both its ends; small systems of Newton are eliminated unrolled; the Cholesky solution replaces its right side in place; the banded system of the fill is a band of its own; the normals of the supports are oriented once per solve.
- **Build settings.** `lto = "fat"`, one codegen unit and `target-cpu=native` for the native kernel: 16 % fewer instructions, 11 % fewer cycles. A release build takes about ten minutes.
- **Correctness found on the way.** The zero margin of the check of an edge's deviation against its tolerance allowed no rounding; it now does.

Tried and not kept: splitting a patch across the direction in which its net reaches farther (fewer places for slivers, but the library part 00184895 went from 2.7 s to 116 s; reverted), a power-form evaluation of NURBS curves (0.75 %, but three parts at a knife edge changed their outcome), a profile-guided build (trained on the library it was slower than none; one trained on half of the parts was not finished), the standard library's `sin_cos` (slower), the product of two ranges as the hull of all four corners side by side, without a branch on the signs (twice as fast on random operands, a quarter slower on those of real parts, whose signs recur), `select_unpredictable` for the choice of the corners (the compiler splits a compound condition into branches again), solving all right sides of a Cholesky at once (slower).

## Open points

- The profile is flat. The largest blocks are the blend (about 12 % inclusive: the march, the fit, sewing), curve against surface (about 11 %), surface against surface (about 10 %), `local_basis` of the B-spline (4.5 % self) and copies of large values by memmove (4 %: `SurfaceDerivatives`, `Evaluation`, `Patch` and `Segment` are copied by value).
- The point in face test is no block any more (2026-12-23, over all parts): the points take 1.1 % of the build, the rectangles beside a face took 2.7 % before the change below. A path along a very flat curve is a clean crossing to `clean_crossings` and a section to the general way; both make the path degenerate.
- `report-132750-move-the-end-of-a-hollow-shell` took 5 to 11 % more cycles with the rounding of ranges without branches than the same state with the old `pm-numerics`. The sizes as constants (2026-12-23) won 5 % back; what of the ranges costs it is open.
- A `Patch` is 4.6 KB by value, whatever its degrees: it is zeroed where it is made and copied where it is returned. What is kept of patches in number is kept compactly (`KeptApproximation`). Copying (5.3 %), zeroing (1.2 %) and allocating (2.1 %) were 8.6 % of the build of all parts, spread over many places; those seen to handle patches made up about 2 %.
- The check after a feature still asks about pairs of an edge and a face that did not change, where another object beside them did: it gets the kept answer of the intersection, but classifies its points and proves the pair apart again.
- `round-a-loft-at-the-crease-of-a-sweep` takes twice the instructions since the blends end on their own cross sections (`3c66c169b`, 2026-12-23: 15.6 to 34.0 G cycles between `3e49a0311` and `8e4cd6d9b`). The cause is not looked for yet.
- A phase that asks ahead wastes the questions behind a failure that were started before it. A bound on the questions ahead, or a way for a running question to see that its list has ended, would cap that.
- The arrangement of the surface Booleans of `pm-operations` could give the inside and the outside pieces from one table; the memo of the answers of a feature already removes most of what the second Boolean of an Extrude asked again.

## Memory

The aim is less than 8 GB for an ordinary part. The 1,333 parts of the tests, each built alone on one thread (2026-12-23, test profile, the largest resident memory of the process, which is 26 MB for the empty program):

| | largest | 99th percentile | 90th | median |
|---|---|---|---|---|
| before | 343 MB | 190 MB | 87 MB | 60 MB |
| patches of the searches shared with the memo of the surface | 290 MB | 173 MB | 83 MB | 60 MB |
| pieces of the blends kept as well | 260 MB | 169 MB | 86 MB | 60 MB |

The number of faces says little: a plate with 900 holes takes 66 MB, 25 cages with 1,350 freeform faces 195 MB. The peak is set by the searches over freeform surfaces. A sample of the live allocations at the peak showed 140 of 230 MB in the patches of the nodes of the search trees, each with all 144 places. The next largest are the nodes themselves (17 MB), the rims of the leaves (30 MB) and the kept spans of the NURBS surfaces of a cage (67 of 138 MB).

## How to measure

In `kernel/`, with `<names>` the 741 tests:

```sh
cargo build --release -p pm-testing --bin pm-testing
PM_THREADS=1 perf stat -e instructions:u,cycles:u -- target/release/pm-testing build --jobs 1 <names>
target/release/pm-testing build --jobs 16 <names>          # the wall time, on a quiet machine
target/release/pm-testing build --json <names> > build.json  # every part with its time, start and thread
```

On a machine that does anything else at the same time, neither the time nor `cycles:u` of a single run says anything: a process that shares its core counts up to 1.7 times the cycles. Run the two builds in turn, several times, and compare the least cycles of each. Measure a small operation on operands recorded from real parts, in their order: random ones defeat the branch prediction and favour the wrong variant.

Compare two builds with the results of `pm-testing run --json` (outcome, counts, volume, area, centre and box within the tolerances above), never by time alone.

## Measurements and history

2026-12-06, Ryzen 7 5800X, WSL2. Instructions of `build --jobs 1` over the 741 parts.

| State | Instructions | Cycles |
|---|---|---|
| Baseline (`main` with the command `build`) | 420.4 G | 184.4 G |
| Events, ring, inface, span, pool, wall | 336.6 G | 126.4 G |
| Release profile with link-time optimization and the native processor | 226.1 G | 95.8 G |
| Primitives, fill, repeated work, blend | 203.8 G | 85.9 G |

Wall time at 16 threads: 4.06 to 4.2 s, 3.33 to 3.68 s after the first integration, 2.16 s with the profile, 1.99 to 2.09 s at the end.

2026-12-22, the rounding of ranges without branches, test profile, one thread, the least of several runs in turn. Operands recorded from three parts: a product 6.5 to 7.0 ns before and 3.7 to 4.0 ns after, a sum 2.8 to 6.8 ns before and about 3.2 ns after, a scaling 5.1 to 7.0 ns before and 3.4 to 4.3 ns after, every result the same bit for bit. `curvature-fillet-on-a-quarter-turn-square-sweep`, half of it arithmetic of ranges: 160.7 to 120.2 G cycles (25 % fewer), 86 % fewer mispredicted branches. Four other dear parts: from 0.5 % fewer to 4.5 % more cycles, against a build from before the refactoring of `pm-geometry` and `pm-geometric-algorithms` of the same day. As WebAssembly (in Node, random operands, the least of two runs, before the sums were rounded in one place) products of jets took 29 to 40 % less time.

2026-12-23, sizes as constants, test profile, one thread, the least of several runs in turn, every result the same bit for bit. Of a bicubic patch: the normals 555 to 250 ns, a value 165 to 80 ns, a cut 360 to 230 ns, a cut of the normals 560 to 230 ns, the bounds of the third derivatives 2.1 to 1.8 µs; the basis functions with their slope 62 to 51 ns at 30 spans. Seven dear parts: 5 to 10 % fewer cycles each, 5 to 16 % fewer instructions, against main of the same morning. What did not help: the coordinates in separate vectors (each step reads what the last one wrote, half overlapping, and waits for it), and constants handed to a closure of `with_places`, which stays a function of its own and gets them as variables.

2026-12-23, cones and bounds, measured the same way against main with the sizes as constants, every result the same bit for bit. The cone of the normals of a bicubic patch 360 to 230 ns, of a biquintic one 930 to 530 ns; the cut of the normals of a biquintic patch 1690 to 970 ns, of a rational bicubic one 1260 to 680 ns (sizes as constants for these as well); the extents of a cone along an axis 145 to 76 ns; the bounds of the derivatives of a cubic curve 1230 to 1110 ns. The seven parts: 3.9 % fewer cycles together, 1 to 4.4 % each, and 2.8 % fewer instructions.

2026-12-23, room for all pieces in the memo of a surface (16,384 enclosures and as many bicubic patches instead of 4,096 and 1,024), measured the same way. The largest surface of the parts is asked for 9,706 different patches; replaying the questions, the patches computed fall from 114,108 to 44,308 in one part and from 96,148 to 48,097 in another. Three of the seven parts take 4.7 to 5.8 % fewer cycles, the other four the same within 0.6 %; the peak of the memory rises from 245 to 284 MB and from 213 to 219 MB in the two parts measured. Replacing the piece that was not asked for longest computes more than keeping the first ones, at the old limits and at twice and four times the limit of the patches.

2026-12-23, the patches of the searches shared with the memo, and the pieces of a `Blend` kept. The first changes the memory, not the time (−5 to +1 %). The second takes 10.3 % of the cycles of `close-a-rib-fillet-at-the-end-of-two-earlier-rounds`, 5.3 % of `report-132750-move-the-end-of-a-hollow-shell`, 2 to 3 % of two other parts with rounds, and nothing where few rounds are searched.

2026-12-23, answers handed from feature to feature and surfaces made once, against the state before it. All 1,333 parts, built anew by both programs, are the same in every number of their snapshots but the counters; 5.6 million evaluations of surfaces and 5.5 million of curves fall away over all parts. Cycles of six dear parts: 11.5 % (`hollow-the-grip-before-drafting`), 9.9 % (`close-a-rib-fillet-at-the-end-of-two-earlier-rounds`), 6.5, 6.1, 3.4 and 0 % fewer, 6.7 % together. The peak of the memory over all parts stays (262 MB after 260 MB). The counts that led there, by the content of the surfaces, curves and ranges: two thirds of the questions of the check about an edge and a face, 82 of 109 lofts and 16 of 20 offset surfaces of one part were asked or made before in the same build. The equal surfaces are made where an operation tries with one set of the blends of a solid taken out and then with another ([`local.rs`](../kernel/crates/operations/src/local.rs)).

2026-12-23, the sides of a rectangle asked whether a lane comes near them, against the state before it. In four parts one question, asked about 170 times in a build, took most of the general intersection of a segment and a lane: a lane that leaves the side of a rectangle along it, 8 to 27 ms each for the place of a touch nobody asked for. Instructions: 16.3 % fewer in `continue-an-intersection-across-a-refitted-planar-lane`, 14.9 % in `cap-a-fillet-outside-the-trim-of-a-neighbouring-round`, 14.7 % in `close-a-rib-fillet-at-the-end-of-two-earlier-rounds`, 11.6 % in `trim-the-interior-fold-of-a-round-on-a-drafted-boss`, under 1 % in two others. All 1,388 parts, built anew by both programs, are the same in every number of their snapshots but the counters. A certificate that the whole lane runs along the segment came first and took nothing off the time: it halves the counters of many parts, but these lanes leave the line.

# Speed of the general G2 fillet

## Goal

Every general curvature-continuous fillet of the measured population builds in less than 500 ms at the 90th percentile (native release build). General means a fillet whose band is a fitted curvature strip; the folded constructions under a symmetry are already fast and are not part of the population. The tee of the [curvature fillet](fillet-curvature.md) took 20 to 48 s before this work, the oblique rim 9.2 s and the arched top rim 5.0 s.

## Principle

No Face ever lies on a row that is not proven, neither after the fillet nor after any later feature. Each row of a delivered Surface is proven on the very net that is returned, its cross sections against the moving section and both its contacts against their supports, and the checks after the fit (support side, departure, contacts of the pieces) run on that net. The Surface ends with its last proven row: whatever grows a Face later finds the end of the data there, as on every net. Speed comes from doing each proof once, on a fit that can pass and for a row that is delivered, and from enclosures that are tight enough to need fewer intervals; no tolerance is loosened, and no check of a delivered row is left out. The fit may change in its knots where the order of the work changes, never in its accuracy.

- **One proof per accepted fit.** The stations shape the fit: refinement halves a span whose midpoint misses, and coarsening merges spans while all recorded stations stay within the allowance. Only the fit the stations accept is proven over intervals. A span the proof rejects is halved, at the breaks it holds where it was merged, and nothing is merged after the first proof, so the repairs end. A proof of a row that the next fit does not change is transferred, not repeated.
- **A fit that cannot pass ends early.** The proof of a row halves its interval itself, down to a millionth of the row, so halving the span brings the fit closer to the exact sections and nothing else. Once the deviation of a span is negligible, 64 times below the allowance, that changes nothing any more: a span whose proof fails twice in a row there ends the fit with the reason of the proof ([`longitudinal.rs`](../kernel/crates/geometric-algorithms/src/blend_build/longitudinal.rs)).
- **The rows beyond the Edge are proven where a Face needs them.** The sheet of a blend reaches far beyond the ends of its Edge, so that whatever ends the blend cuts it, and its Faces keep little of that reach. The rows over the Edge are proven with their fit. Those beyond it are fitted to the same accuracy, with a margin at their stations that leaves room for the proof ([`StationDemand`](../kernel/crates/geometric-algorithms/src/blend_build/curvature_fit.rs)), and owe the proof ([`RowsBeyond`](../kernel/crates/geometric-algorithms/src/blend_build/curvature.rs)). When the sewing has cut the pieces, the rows under their Faces are proven, and beyond these the rows of one width of the band, at each end as far as they find a proof one after the other; the Surface ends there ([`stitch.rs`](../kernel/crates/operations/src/blend/stitch.rs)). This has two costs. A later feature can grow the Face over that width at most, and is refused beyond it with the end of the data. And a blend with a Face on a row that finds no proof runs twice, the second time with every row proven with its fit, which divides a row that fails and ends a band before one that no division helps; the trace says so and counts it (`BlendProofReruns`).
- **Enclosures from values at nodes.** A quintic over an interval is bounded by its values at twelve Chebyshev nodes and the sixth derivative over the interval, instead of a Taylor expansion whose ranges of all six derivatives widen together. Supports and guides that have a closed form are evaluated in it, so a value at a node is a point; a loft is the sum of the closed forms of its sections with their weights, and a sweep along a line or around a circle, with a twist or without one, carries that of its profile in the turning frame ([`SurfaceMap`](../kernel/crates/geometry/src/closed_form.rs)). A sweep around a circle is also what a free-form profile revolved about an axis becomes. A closed form takes the polynomial of a knot interval as a whole and counts its powers from the middle of the interval asked. Cut to that interval, the points of the polynomial are rounded, and the second derivative formed from them is off by the rounding divided by the square of the interval's width: the proof beside a knot, whose intervals shrink towards it, then fails on every one of them.
- **Every proof by the values at nodes.** The contacts of the springs with the supports are bounded like the rows: by the values of the difference of the two forms at the nodes and its sixth derivative over the interval, wherever both surfaces and both curves in the parameter plane have every derivative order there.
- **A station is projected once per basis.** The trials of one fit share their stations, and a station's transverse projection depends only on the station and the basis. The projections are kept across the trials of a fit and checked by equality of the station and the knots, so a kept projection gives the fit a fresh one gives.
- **The band of an Edge that runs out is built once.** Where the propagation takes up an Edge on which the blend runs out, only the band tells whether the blend fits there. It stays with the chain, together with what it was asked for, and the trace takes it where it asks for the same ([`Chain::bands`](../kernel/crates/operations/src/blend/definition.rs)).
- **No search that cannot succeed.** The band touches its support along the spring, so its departure from the support is searched inside the trims only; a search over the whole surfaces runs into its limit of pairs there.
- **A proof is kept by what it reads.** The proof that a row of a strip touches its support along the spring reads the row's controls, its knots and domain near the row, the spring and the support; a later strip of the same fit or of its extension whose row reads the same data has the proof ([`KeptContacts`](../kernel/crates/geometry/src/blend_curvature/contacts.rs)).
- **Independent questions side by side.** The bands of the Edges of a blend and the pieces of its sheet, the crossings, triple points and rim events of the sewing, the rows a joined strip compares with its source, the stations of a transverse projection, and the rectangles of one generation of a clearance proof are asked on the threads of the pool, and taken in their order, so that the outcome is the one of the serial order. The intervals of a row proof are refined from the first one on, a few of those that wait side by side ([`refine_slots`](../kernel/crates/trace/src/parallel.rs)): its outcome and its counted work are those of the depth-first refinement one interval after the other, and a row that cannot be proven at its first unproven place is given up after about as many steps as it may be halved, not after all its intervals. The rows of a trial move the bounds of the previous trial without holding the lock of the trials.
- **The size at a place is the law at the travel to it.** For a size that varies along the edge, the size at a node of a row proof is the law at the distance travelled to the node, from the kept quadrature, instead of an expansion from the middle of the interval whose remainder widened every equation at the nodes. Places of one piece of the quadrature share its expansion, places beyond the kept stretch one quadrature from its end.
- **Two nets are compared on numbers.** How far a refined net and its source lie apart, and their derivatives across, follows from the Bernstein coefficients of both over the same part: these are computed on numbers, with one bound for all roundings of an order, instead of on ranges step by step ([`Segment::compare_polynomial_controls_over`](../kernel/crates/geometry/src/bernstein.rs)).
- **One basis per node.** The patches of a row share their span in u, so the Bernstein basis at a node of a proof is enclosed once and every column of every patch is a sum by it with one bound ([`BasisAround`](../kernel/crates/geometry/src/bernstein.rs)).
- **A lift is corrected from what the prediction misses.** The height enclosure of the departure proof predicts the lift of a cell and its height affinely, both rates included, and corrects the lift from the residual of the second order ([`SurfaceGraph::height`](../kernel/crates/geometry/src/surface_graph.rs)); a Taylor cell checks the domain on its region, where it is used, not on the box its rounded half widths cover.

## Open points

- The domain of the transverse basis is the common reach of all stations, so a new station with a shorter reach moves the outer knots and every station is projected again; on the tee two of eight trials project all their stations.
- Each trial strip proves the regularity of its extensions when a contact proof asks its domain ([`NurbsSurface::regular_range`](../kernel/crates/geometry/src/nurbs_surface.rs)); on the plain edge of a block that takes a third of the time.
- The proof intervals of a row are limited by the certificate of forward motion, which takes the partial S_v over the whole patch, and by the Jacobian over the whole interval. The plain edge of a block needs 16 proof intervals of 6.7 ms each on a row of 20 mm whose bounds are a tenth of the allowance.
- Guide kinks: the guide of the tee is a C1 cubic with 76 pieces whose second derivative jumps by 2 % at each knot; the fit refines around every knot (76 to 308 rows). The fit can end at joints and share the Curve there ([`Net::joined`](../kernel/crates/geometric-algorithms/src/blend_build/curvature_fit.rs)), but the production path passes no joints and the rate of a solution at a knot is one-sided.
- The goal is not reached: at a load of 2 to 9, 15 of the 25 parts take 500 ms or more (below). The parts above it use 9 to 17 CPU-s, so at 16 threads they need half to a third of their work, not only more threads.
- The departure from a support along a curvature-continuous spring. The height of the band over the support grows like c·d³ with the distance d from the spring, so it reaches the exit level (the tolerance, 10⁻⁶) where its rate is only about 3·c^⅓·10⁻⁴; the proof certifies the crossing by a positive rate, so its cells must resolve the rate to that, cells of 0.002 to 0.005 across the whole length of the spring: the boss with a rounded foot takes 123,354 height enclosures (5.5 CPU-s), the crossing cylinders 51,156. A certificate of the third order next to the spring (the third derivative of the height away from it positive, its value and first two derivatives bounded at the spring, as the contact proof bounds them) would need a few cells there; it is a new rule of the proof and needs a decision.
- The walk beyond a change of support along a cliff edge grows its reach in doubling steps, and every step is a complete certified fit (contacts, retained springs, departure) that only serves to find where the ball leaves the edge: on the revolved teardrop two walks take 942 of 1822 ms, with 18 certified fits each. Searching on the fit alone, or on the exact sections, and certifying the piece that is kept would leave one certificate per walk.
- The contact of a spring with a guided loft has no closed form for the enclosure by nodes and falls back to the mean value theorem, which converges linearly: on the report 021225 the proofs need 51,220 enclosures for 342 contacts (150 each, against one or two elsewhere), the curvature mismatch of the fit being half the allowance.
- Row proofs are a third of the main thread. Where a size is constant they halve their interval for three reasons: the Newton certificate over the interval does not contract with one preconditioner (the hollow sphere with a collar: 477 of 563 failed proofs, intervals of 0.05 against rows of 1.4), the true error of the fit lies just below the budget (the crossing cylinders: the centre at 0.91 to 0.98 · 10⁻⁶), or the motion is fast (sixth derivatives of 10⁴). Certifying the halves of an interval each with its own preconditioner saves a fifth of the proofs of the sphere and nothing elsewhere. A preconditioner that varies along the interval, from the derivative of the Jacobian, would contract over longer intervals; it needs the Jacobian as a jet in u.
- A share of the budget for the stations of the fit (the stations accept within ¾ or ½ of it, the proof keeps the rest as its margin) gives the crossing cylinders 14 % and the oblique rim 24 % fewer instructions, the sphere and the boss nothing, and is not monotone in the share; not done.
- The Newton steps at the three samples of a proof (a fifth of its time) repeat between neighbouring intervals; keeping them per row would make the predictor depend on the order of the proofs.
- The cuts of the sewing with the faces of the body (about 0.8 s on the report 001314) interleave the table of points with retries; computed per pair of piece and face and committed in order, they could run side by side. The rim events are asked side by side now; cutting the rims of the face loop side by side gave nothing measurable.
- The material check after the sewing proves the clearance of each retained band from each wall one after the other.
- The pieces of the trace after the strip (about 0.5 s on the tee).

## How to measure

In `kernel/`, with the parts of the population in `<dir>` and `<test>` one of them:

```sh
cargo build --release -p pm-testing --bin pm-testing
target/release/pm-testing phases --parts <dir> <test>          # the time of each phase of the regeneration
perf stat -x, -e task-clock,instructions:u -- target/release/pm-testing phases --parts <dir> <test>
```

The machine is shared, so wall times vary by a factor of two; compare instructions and CPU time.

## Measurements and history

2026-12-19, fast release build (no link-time optimization), load 40 to 60.

| State | Tee | Oblique rim | Arched top rim |
|---|---|---|---|
| Before (Taylor proof, untrimmed search first) | 20 to 48 s | 9.2 s | 5.0 s |
| Node proof, closed forms, one trimmed search | 11.3 s wall, 17.1 CPU-s, 150 G instructions | 4.5 s wall, 13.0 CPU-s | 5.3 s wall, 8.0 CPU-s |
| Fit order, contacts by nodes, kept projections | 13.3 s wall, 21 CPU-s, 128 G instructions | 4.6 s wall, 7.6 CPU-s, 55 G | 8.2 s wall, 10.9 CPU-s, 73 G |

The last row was measured at load 20 with more threads busy than the earlier ones; the instructions are the comparable figure (tee 150 G, rim 142 G with the mean value contacts on the plane, arch 87 G before the kept projections). On the rim, the contacts with the plane of the top face fell back to the mean value theorem until the plane had a map: 18.7 CPU-s before, 6.5 after. The population (107 parts with a fitted strip or a time-out, four at a time under load): 17 build, median 6.4 s, 90th percentile 20 s; 53 fail after the fit and 37 take more than 60 s.

2026-12-20, fast release build, the 25 parts of the population that build, each the better of two runs, the two states interleaved, load 28 to 53:

| State | Median | 75th percentile | 90th percentile | Largest | At 500 ms or more |
|---|---|---|---|---|---|
| Before the kept contacts (c4ecdbb81) | 1860 ms | 3183 ms | 6445 ms | 11212 ms | 25 |
| Kept contacts, sewing and refinement side by side, clearance by generations, sizes by travel, one basis per node | 1517 ms | 2723 ms | 5098 ms | 6399 ms | 24 |

Instructions of single parts for the steps of that day: the guided loft beside an extrusion 307.6 to 255.9 G (kept contacts); the course around the rim of a cylinder 65.1 to 48.8 G (sizes by travel); the hollow sphere with a collar 133.7 to 115.7 G (one basis per node). The sewing of the revolved teardrop went from 1150 to 460 to 600 ms (clearance by generations), that of the report 001314 from 2240 to 1810 ms (crossings side by side).

Later that day: the rim events of the sewing side by side (sewing of 001314 1360 to 1019 ms); the intervals of a row proof in generations (the block part 1007 to 630 ms at the same 8.0 G); the stations of a projection side by side (crossing 1589 to 1491 ms, D boss 1177 to 1096 ms); a Taylor cell that checks the domain on its region (report 021225: 253 to 90 G, 36 to 14 CPU-s; its departure proof refused about 390,000 cells in a band of 3·10⁻⁴ below the end of the data, where the rounded box of the cell reached past it); the bounds of the previous trial moved without the lock (crossing 1.63–1.92 s to 1.31–1.42 s); the lift corrected from the residual of the affine height (hollow sphere with a collar 115.6 to 93.2 G, 159,576 to 72,734 height enclosures).

The 25 parts at `dbcf2c6f9` (before the affine height), each the better of two runs, load 5 to 9:

| Part | Fillet | Sewing |
|---|---|---|
| arc edge of a revolved lens | 266 ms | 59 ms |
| linear course up to an oblique end face | 375 ms | 55 ms |
| linear course along one edge of a block | 389 ms | 65 ms |
| oblique rim of a cylinder | 412 ms | 1 ms |
| spindle, sketch plane edge | 417 ms | 186 ms |
| smooth course along one edge of a block | 468 ms | 67 ms |
| report 150240 | 517 ms | 152 ms |
| report 225111 | 580 ms | 130 ms |
| crossed revolved arc segments | 637 ms | 137 ms |
| smooth course through a place inside an edge | 658 ms | 55 ms |
| spindle intersected | 690 ms | 216 ms |
| linear course through a place inside an edge | 693 ms | 63 ms |
| linear course along the top chain of a D | 840 ms | 119 ms |
| move face, round of a course | 943 ms | 65 ms |
| corner and foot edges of a D boss | 1145 ms | 89 ms |
| boss with a rounded foot | 1176 ms | 73 ms |
| linear course around the rim of a circle | 1359 ms | 120 ms |
| report 231045 | 1590 ms | 5 ms |
| report 231107 | 1760 ms | 5 ms |
| crossing cylinders | 1822 ms | 109 ms |
| revolved teardrop | 2070 ms | 206 ms |
| report 021225 | 2217 ms | 137 ms |
| report 021225, r = 49 | 2293 ms | 129 ms |
| report 001314 | 2656 ms | 1151 ms |
| top rim of an extruded spline arch (load 13 to 39, three runs) | 848 to 1063 ms | 330 ms |

At load 2 to 5, minutes later, 10 of the other 24 took less than 500 ms (the report 150240 354 ms, 225111 393 ms, the spindle intersected 448 ms, the linear course through a place inside an edge 478 ms); the times vary by a fifth from run to run.

2026-12-26, the report 202502 (a round of 5 with a curvature-continuous section around the top of a loft, six bands of 79 to 98 mm), fast release build, the whole part, against the state before the closed form of a loft and the comparison on numbers: 66.2 to 35.1 CPU-s, 525 to 255 G instructions. The loft had no map, so each contact with it took the mean value theorem (32 % of the time), and the steps of the comparisons on ranges took another third. The body is the same: the same 14 Faces at the same places, their areas within a relative 10⁻¹³.

On the tee the 612 row proofs took 50 CPU-s with the Taylor form and 12.4 CPU-s with the nodes. The untrimmed search for the departure of the band took 14.8 s and 15.8 s on the two sides and never succeeded on its 308 rows; the trimmed search alone takes 41 ms and 47 ms with the same verdicts.
