# The time of the gate

## Goal

The four slow steps of the gate together take less than 100 s on the development machine (Ryzen 7 5800X, 8 cores, 16 threads), with a warm build cache and without a test less or a check weaker: `cargo nextest run --workspace`, `cargo test --workspace --doc`, `cargo dylint --all -- -p pm-wasm --target wasm32-unknown-unknown` and `npm run e2e`. On 2026-12-08 they took 1189 s (130 + 27 + 30 + 1002), the e2e step then against both kernels.

The e2e step runs the tests against one kernel, the faster one: the user decided so. Both take the same time for the tests (measured 2026-12-08, four pages at a time, each project alone: native 287 s wall and 3011 CPU seconds, WebAssembly 288 s and 3132 CPU seconds, on a machine loaded by other builds), but after a change of the lowest crate the debug server builds in 13 s (16 CPU seconds, incremental) and the WebAssembly module in 200 s (411 CPU seconds). `npm run e2e` therefore runs the project `native`; `npm run e2e:wasm` runs the same tests against the WebAssembly kernel on request.

## Principle

The wall time of a step is bounded from below by two numbers: the CPU work it does divided by the threads of the machine, and its longest chain of work that cannot run side by side (the longest single test, a server that answers one request after the other). The gate gets fast by lowering both bounds and then reaching them, never by checking less:

1. **No work twice.** Nothing is built that is already built (no build that overwrites another one's artifacts), and nothing is computed twice for the same check.
2. **No waiting for time.** A test waits for the event it needs (the kernel answered, the camera stopped), never for a fixed time and never longer than a poll interval after the event.
3. **Everything independent runs side by side.** No test is longer than its share of the budget: a test over many independent cases runs them on all threads, or is one test per case; no serial resource (a server that handles one request at a time) makes independent tests queue.
4. **Less CPU per check.** Where the CPU work itself is above the budget, the work of the kernel or of the test is made cheaper (faster algorithms, no redundant computation), with the same checks.

## Budget

With 16 threads, 100 s are at most 1600 thread-seconds for all four steps, and less in practice: two threads of one core do not give twice the work of one.

| Step | Wall (2026-12-08) | CPU | Longest chain |
|---|---|---|---|
| `nextest` | 130 s | 1473 s (user 1349, system 124) | 94 s (`extend` over every sheet), 84 s (enclosures of jets of ranges); after point 5, alone, 19 s (the round trips through STEP of five parts side by side) and below 15 s for every other test, the rest single cases of the kernel (point 5) |
| doc tests | 27 s | 30 s (user 18, system 12) | the doc tests of 24 crates one crate after the other (point 8) |
| dylint (wasm) | 30 s; 1.3 s warm after point 1 | 0.6 s warm | rebuilt because another build overwrote its artifacts (point 1); now nothing is rebuilt |
| e2e | 1002 s | | 121 s building the WebAssembly kernel (point 1); 580 s native tests one after the other (point 3) |

The kernel's tests alone use more CPU than the budget allows for all four steps, and the e2e tests use about four times the budget. The goal therefore needs point 4, not only scheduling.

Where the CPU of the e2e tests goes: every page prefilters the studio light once on the GPU (`StudioLight.textures`: the reflections of six roughness levels, 96 or 160 samples per texel, the irradiance and the reflectance table with 512 samples per texel, about 65 million samples). On SwiftShader that takes about 26 CPU seconds per page, spread over all threads (measured: 29 CPU seconds of the GPU process in the three seconds after a part is shown, 3 with one sample per texel). With 214 pages that is about 5500 CPU seconds, 350 s of the whole machine: the floor of the e2e step as long as every page prefilters. A frame of the viewer itself is cheap (one draw per change; a hover draws nothing on the GPU).

Where the CPU of the kernel's tests goes (each crate's tests alone, `nextest -E 'package(…)'`): `pm-testing` 869 s (91 s wall; the part tests alone 386 s), `pm-operations` 191 s, `pm-geometric-algorithms` 92 s, `pm-subd` 71 s, `pm-numerics` 52 s, `pm-api` 36 s, `pm-features` 25 s, `pm-geometry` 18 s, the rest below 5 s each.

## Open points

1. ~~The scripts of the app ran cargo from `app/`, outside the kernel's configuration; their builds and the kernel's own overwrote each other.~~ Done: cargo runs in `kernel/`.
2. ~~The debug server handles one request at a time, so the native e2e tests run one after the other (580 s).~~ Done: it handles different sessions side by side; the native project runs four pages at a time (107 tests in 302 s).
3. Fixed waits in the e2e tests (`waitForTimeout`: 1.5 s for the camera after a sketch opens, 1 s twice in `evaluate`) and poll intervals that grow to 1 s.
4. The start of every e2e page: loading the app from Vite's development server and compiling the 21 MB WebAssembly module, about 1.8 s per test.
5. ~~The two longest kernel tests (94 s and 84 s under the load of the step) are longer than the budget of the whole step. Alone they take 30 s (`reciprocals_quotients_and_roots_of_jets_of_ranges_enclose_the_exact_ones`, one thread over a million inputs; compressing the exact expansions of its oracle changes nothing, they are short) and about 90 s (`extend`, one thread over the sheets of all part tests).~~ Done: the enclosure tests check their million inputs in 100 batches on the pool, each batch from a generator seeded by the test's seed and its number (the longest 7 s under a load average of 45); `extend` builds its parts and then runs its 1918 extensions on the pool, each on a clone of its built part (22 s under a load average of 47). Further tests that went through independent cases one after the other now run them on the pool or are one test per case: the hollows of a SubD box, the cases of the SubD interoperation, the imported edges, the touching matrices, the round keeping the rim of a hole, and the cost tests of the large cage and the cage of ten thousand faces. The integration tests of `pm-testing`, which hold the longest tests, start first (`kernel/.config/nextest.toml`): before, nextest started them after the tests of every other crate, and they ran alone at the end. Left, each a chain of the kernel's work, not of the scheduling (alone, under a load average of 20 to 50):
   - `walkthroughs`: about 14 s, one stop after the other in the binary `walkthrough`; every stop regenerates its part five times, twice for the determinism and three times for the median of the times of its steps, which the test does not check.
   - `extend`: three single extensions by 5 mm of fills, 10 to 11 s each on one thread, and building `meownurbs/a-fill-with-a-small-corner-between-two-pieces-does-not-fold`, 4.5 s.
   - `imported_edge_tests::the_touch_of_a_round_along_its_side_is_answered_over_its_continuation_too`: one of its four pairs, about 9 s.
   - The round trip through STEP of `step`, about 19 s for the five parts side by side; the cost tests of the large cage in `pm-subd`, 5 and 7 s, most of it the regular range of the extension of every surface (printed, not asserted).
6. The CPU of the kernel tests (1473 s): where it goes, which tests compute the same thing, what the kernel can do cheaper. Point 5 moved work between threads, not away: the step's CPU stays about 1490 s, so its wall cannot fall below about 93 s on 16 threads.
7. The studio light is prefiltered by every page (see the budget): about 26 CPU seconds per e2e test on SwiftShader. Open: precompute it, prefilter with fewer samples, or something else; a decision about the rendering.
8. The doc tests: cargo runs the doc tests of one crate after the other, 24 calls of rustdoc. Each crate's doc tests are already merged into one binary (edition 2024; `all doctests ran in …; merged doctests compilation took …`), and nothing is rebuilt after `nextest`. Of 23.5 s, 17.5 s compile the merged binaries (up to 3 s for `pm-numerics` and `pm-geometry`), about 6 s rustdoc reading the crates (2 s for `pm-protocol`). The four largest crates side by side take 4.7 s instead of about 10 s one after the other. Open: running them side by side needs one cargo call per crate, and `cargo test -p <crate> --doc` resolves the features `test-support` of `pm-geometry`, `pm-font` and `pm-face-algorithms` by the crates it selects (cargo's `resolver.feature-unification = "workspace"` is not stable in 1.99), so it builds a second set of the libraries above them. Either those features become crates of their own (no feature that differs with the selection), or the step stays one call; a decision about the layout of the crates and the gate's command.

## Measurements

- 2026-12-08, before point 1: fmt 5.4 s, clippy 0.3 s (cached), nextest 130.1 s, doc tests 26.6 s, dylint 0.8 s (cached), dylint wasm 29.8 s, typecheck 0.4 s, oxlint 2.6 s, Prettier 6.7 s, Vitest 22.3 s, e2e 1002.2 s (of which 121 s building the WebAssembly kernel; test time summed per project: wasm 1180 s on 4 pages at a time, native 580 s on one).
- The part tests in `nextest` (`every_part_test_of_the_repository_passes`) take 26 s alone and 386 s of CPU.
- 2026-12-08, point 5, with two other processes working on the machine (load averages of 45 to 94, so the walls are high and only roughly comparable): `nextest` before 257.5 s wall, 1436 s CPU (user 1324, system 112), the last tests the long ones of `pm-testing`, started at 70 s; after 154.8 s, 1490 s CPU (user 1365, system 125). Doc tests 26.2 s, 30 s CPU (load 24). Dylint wasm warm 1.3 s, also after `clippy`, `nextest` and the native dylint, nothing rebuilt (dylint checks with its own toolchain in `target/dylint/target/`, apart from every other build); after a change of `pm-numerics` 22.7 s wall, 13 s CPU, the 19 crates up to `pm-wasm` checked again.
- 2026-12-09, the native e2e project, four pages at a time, each run alone on a machine loaded by other processes (load average about 50 in every run, so only the runs among each other compare): before the motion 368 s wall, 3019 CPU seconds (user 2166, system 854), test time summed 1426 s; with the pages in reduced motion 313 s, 2909 CPU seconds, 1225 s summed. All 107 tests passed in both.
- A simple sketch test (`two lines become collinear`, wasm, alone): 5.2 s, of which 1.5 s fixed wait for the camera, 0.8 s loading the page, 1.0 s until the kernel is ready.
