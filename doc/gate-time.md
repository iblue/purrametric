# The time of the gate

## Goal

The four slow steps of the gate together take less than 100 s on the development machine (Ryzen 7 5800X, 8 cores, 16 threads), with a warm build cache and without a test less or a check weaker: `cargo nextest run --workspace`, `cargo test --workspace --doc`, `cargo dylint --all -- -p pm-wasm --target wasm32-unknown-unknown` and `npm run e2e` (both kernels). On 2026-12-08 they took 1189 s (130 + 27 + 30 + 1002).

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
| `nextest` | 130 s | 1473 s (user 1349, system 124) | 94 s (`extend` over every sheet), 84 s (enclosures of jets of ranges) |
| doc tests | 27 s | | compiling the doc tests of 24 crates |
| dylint (wasm) | 30 s | | rebuilt because another build overwrote its artifacts (point 1) |
| e2e | 1002 s | | 121 s building the WebAssembly kernel (point 1); 580 s native tests one after the other (point 3) |

The kernel's tests alone use more CPU than the budget allows for all four steps, and the e2e tests use about four times the budget. The goal therefore needs point 4, not only scheduling.

Where the CPU of the e2e tests goes: every page prefilters the studio light once on the GPU (`StudioLight.textures`: the reflections of six roughness levels, 96 or 160 samples per texel, the irradiance and the reflectance table with 512 samples per texel, about 65 million samples). On SwiftShader that takes about 26 CPU seconds per page, spread over all threads (measured: 29 CPU seconds of the GPU process in the three seconds after a part is shown, 3 with one sample per texel). With 214 pages that is about 5500 CPU seconds, 350 s of the whole machine: the floor of the e2e step as long as every page prefilters. A frame of the viewer itself is cheap (one draw per change; a hover draws nothing on the GPU).

Where the CPU of the kernel's tests goes (each crate's tests alone, `nextest -E 'package(…)'`): `pm-testing` 869 s (91 s wall; the part tests alone 386 s), `pm-operations` 191 s, `pm-geometric-algorithms` 92 s, `pm-subd` 71 s, `pm-numerics` 52 s, `pm-api` 36 s, `pm-features` 25 s, `pm-geometry` 18 s, the rest below 5 s each.

## Open points

1. ~~The scripts of the app ran cargo from `app/`, outside the kernel's configuration; their builds and the kernel's own overwrote each other.~~ Done: cargo runs in `kernel/`.
2. ~~The debug server handles one request at a time, so the native e2e tests run one after the other (580 s).~~ Done: it handles different sessions side by side; the native project runs four pages at a time (107 tests in 302 s).
3. Fixed waits in the e2e tests (`waitForTimeout`: 1.5 s for the camera after a sketch opens, 1 s twice in `evaluate`) and poll intervals that grow to 1 s.
4. The start of every e2e page: loading the app from Vite's development server and compiling the 21 MB WebAssembly module, about 1.8 s per test.
5. The two longest kernel tests (94 s and 84 s under the load of the step) are longer than the budget of the whole step. Alone they take 30 s (`reciprocals_quotients_and_roots_of_jets_of_ranges_enclose_the_exact_ones`, one thread over a million inputs; compressing the exact expansions of its oracle changes nothing, they are short) and about 90 s (`extend`, one thread over the sheets of all part tests).
7. The studio light is prefiltered by every page (see the budget): about 26 CPU seconds per e2e test on SwiftShader. Open: precompute it, prefilter with fewer samples, or something else; a decision about the rendering.
6. The CPU of the kernel tests (1473 s): where it goes, which tests compute the same thing, what the kernel can do cheaper.

## Measurements

- 2026-12-08, before point 1: fmt 5.4 s, clippy 0.3 s (cached), nextest 130.1 s, doc tests 26.6 s, dylint 0.8 s (cached), dylint wasm 29.8 s, typecheck 0.4 s, oxlint 2.6 s, Prettier 6.7 s, Vitest 22.3 s, e2e 1002.2 s (of which 121 s building the WebAssembly kernel; test time summed per project: wasm 1180 s on 4 pages at a time, native 580 s on one).
- The part tests in `nextest` (`every_part_test_of_the_repository_passes`) take 26 s alone and 386 s of CPU.
- A simple sketch test (`two lines become collinear`, wasm, alone): 5.2 s, of which 1.5 s fixed wait for the camera, 0.8 s loading the page, 1.0 s until the kernel is ready.
