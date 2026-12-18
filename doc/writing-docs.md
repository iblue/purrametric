# Writing docs

This file describes how the code of the kernel is documented: what belongs in a doc comment, how test cases for the docs are specified, how an algorithm records its steps and what is checked before a commit.

The principle: **the docs have no content of their own that could be forgotten.** Texts live as doc comments on the code. Images, numbers, steps, times and callers are produced from the kernel during the build and are never maintained by hand.

## What lives where

| Content | Place | Language |
|---|---|---|
| rules for code and way of working | `AGENTS.md` (`CLAUDE.md` is a symlink to it) | English |
| overview of the project, quick start, license | `README.md` | English |
| what the kernel and the UI can do, feature by feature | `doc/features.md` | English |
| layout, prerequisites, starting, checking | `doc/development.md` | English |
| contract and behavior of a function | doc comment on the code | English |
| test cases of the docs | `kernel/walkthroughs/blend.toml`, `surface_intersect.toml` | English |
| explanatory text and code excerpt of a step | `kernel/walkthroughs/steps.toml` | English |
| which page shows which instrument | `kernel/walkthroughs/pages.toml` | English |
| text and values of a run | `Trace::step` in the code | English |
| generator of the pages | `tools/walkthroughs/` | English |
| built docs | `kernel/target/walkthroughs` | English, ignored by git |

The built docs are entirely English, because they are produced from the code. The code does not refer to the Markdown files.

## Status

Everything below is in the repository, with two exceptions:

| Building block | Status |
|---|---|
| lint that requires `# Parameters` and `# Examples` on every public function | planned |
| constant `Step` in the code, so that every step must fire in a case | planned |

`# Parameters`, `# Returns` and `# Examples` are complete on 9 functions so far. New code follows this, existing code is brought up to date crate by crate from the bottom up.

## The doc comment

A doc comment begins with what the function does, in such a way that it can be used without the code. Then come the sections in this order.

Design decisions do not live in the code: no comments with `Decision:`, `Deviation:`, `Rejected:` or `Why:`, no rejected alternatives, no deviations from a plan, no measurement logs and no history of a case (bug reports, suite runs, dates). A comment says what the code does, under which conditions and with which limits. Why it does it this way and what was rejected goes into the commit message, for larger designs into a Markdown file under `doc/`.

| Section | Content | Required |
|---|---|---|
| `# Parameters` | every parameter of the signature | if there are parameters |
| `# Returns` | what the result means, not just its type | if there is a result |
| `# Preconditions` | what the caller guarantees; violated = bug | if there are any |
| `# Errors` | every kind of failure and when it occurs | if it is a `Result` |
| `# Cost` | complexity, evaluations, allocations | where the docs name costs |
| `# Examples` | a call as a doctest | every public function |

A complete example:

````rust
/// A root of `f` in [a, b], where f(a) and f(b) have different signs.
///
/// Newton, safeguarded by bisection: a Newton step that leaves the bracket is replaced by halving.
///
/// # Parameters
/// - `f`: the function; returns f(t) and f'(t) at t. The derivative only proposes Newton steps, so a rough one
///   costs steps, not correctness.
/// - `a`: the lower end of the bracket.
/// - `b`: the upper end of the bracket, with a sign of f opposite to that at `a`.
/// - `target`: the size of |f| that counts as zero, in the unit of f.
///
/// # Returns
/// The root, with |f(root)| < `target` or inside a bracket no wider than the parameter resolution.
///
/// # Preconditions
/// a < b, both finite; f(a) and f(b) are not NaN and have different signs, or one of them is 0; `target` ≥ 0.
///
/// # Errors
/// [`SolveError::NotConverged`] only if `f` returns NaN.
///
/// # Cost
/// One evaluation of `f` per step, no allocation.
///
/// # Examples
/// ```
/// use pm_numerics::Roots;
///
/// // t² − 2 changes sign on [0, 2]: the root is √2.
/// let f = |t: f64| (t * t - 2.0, 2.0 * t);
/// let root = Roots::find_in(f, 0.0, 2.0, 1e-12).expect("f is finite");
/// assert!((root - 1.414_213_562_373).abs() < 1e-9);
/// ```
pub fn find_in(mut f: impl FnMut(f64) -> (f64, f64), a: f64, b: f64, target: f64) -> Result<f64, SolveError> {
````

### Parameters

Each line has the form ``- `name`: meaning``, continuation lines are indented. The page generator stops if the list does not match the signature, in both directions. `self` is not listed.

The description says what the parameter does in the algorithm and names the unit. `tol: the tolerance` says nothing that is not already in the name. `tol: the distance within which the surfaces count as meeting, in model units` explains it. For a closure it says what it is called with and what it returns. Where a value is a trade-off, that is stated too, e.g. `A larger L costs evaluations, a smaller one can lose zeros.`

### Examples

An example is a doctest and runs with `cargo test --doc`, so it cannot become outdated.

- It shows the typical call with realistic values and checks the result with `assert`.
- It explains in a comment why the result is right, e.g. why exactly two intersection points come out.
- Setup that distracts from the call is hidden with `# `, as in rustdoc. The call itself and everything needed for it stays visible.
- A private function cannot be called as a doctest. Its page instead automatically shows its first real call.

### How much a function needs

| Level | Examples | Docs |
|---|---|---|
| operation | `OperationsWorld::blend` | all sections, catalog with ladder and every error, walkthrough |
| algorithm | `GeometricAlgorithmsSurface::intersect`, `Lipschitz::isolate` | all sections, walkthrough down into the numerics |
| function | `Surface::foot` | all sections, doctest |
| private helper | `Search::seed` | description and parameters |
| getters and setters | read or set a field | nothing, they get no page of their own |

## Specifying test cases

For each function with a walkthrough there is a catalog file in `kernel/walkthroughs/`. A case is not a second test system: it points to an existing part test (`part`), an intersection test (`test`) or a small model (`model`) and names the stops of its parameter with the result that each stop must deliver.

```toml
function = "OperationsWorld::blend"

[[case]]
id = "cube-with-a-hole"
title = "Block with a hole"
group = "ladder"
why = "From r = 5 the contact curve runs across the hole: a third cut, the blend against the wall of the hole."
part = "fillet/hole-crossing-the-contact-curve"
stops = [[3.0, "Built"], [5.5, "Built"], [10.0, "Built"], [20.0, "Built"]]

[[uncovered]]
error = "Operation.Blend.ConsumesBody"
reason = "The second defence behind the check of the contact curves: no test reaches it."
```

- **`group`:** `ladder` for the ladder, `error` for an error case, `bug` for an error of the kernel that a scan has found.
- **`why`:** one sentence on what this case shows that is new. If this sentence is hard to write, the case shows nothing new.
- **Ladder:** it begins with the simplest case and increases in the order in which the algorithm is to be understood, e.g. cube, cube with hole, mitre, corner cap, free form, free form with mitre and cap.
- **Error case:** it contains the last good stop before the error, because that shows the limit.
- **Every error needs an example:** a `match` without a default arm in the code of the catalog does not let a new variant compile until it has a case or a justified entry `[[uncovered]]`.
- **`[[uncovered]]`:** the reason says why there is no example. "Not done yet" is not a reason.

Candidates for error cases come from the error scan, which runs all parts with fillet over a range of radii. If it aborts with `Internal.*`, that is a bug of the kernel and not an error case for the user.

## Recording steps

A walkthrough is a recorded run of the real kernel. Each phase of an algorithm records itself with `Trace::step`:

```rust
Trace::step(Module::GeometricAlgorithms, "ssi.seed", || {
    (
        format!("start at {position:?}, corrected in {steps} steps"),
        vec![Tagged::new("seed", TracedPoints::new(vec![position]))],
    )
});
```

- **Key:** `<area>.<step>`, e.g. `blend.B1`, `ssi.seed`, `num.isolate`. It is stable, because snapshots and links depend on it.
- **Closure:** everything only the docs need (text, clone of a World) is computed in the closure. It runs only at the level `Full`, so otherwise a step costs only a check.
- **Result unchanged:** a step never changes the result. The test runner compares the results of the trace levels within the tolerance of two equal shapes.
- **Roles:** `Tagged::new` gives a value its role and thus color and representation. `uv.*` draws into the parameter plane, `plot.*` into the plot, everything else into the 3D view.
- **Explanatory text:** every key has an entry in `kernel/walkthroughs/steps.toml` with title, text and the code that does the step. If the line `anchor` is missing in the code, the build stops.
- **Point in time:** a step stands at the end of its work, then its Δ is its duration. If it is recorded only afterwards, it takes the time at which the work ended with `Trace::step_at`. Without that, e.g. all levels of a subdivision would stand at the same point in time.
- **Page of a function:** if a function runs within an operation, `steps` in `pages.toml` shows on its page only the steps whose keys begin that way, and the camera follows what the step draws. Steps in deeper crates (e.g. `fold.*` in `pm-geometry`) draw with the values from `pm-numerics`, because the tessellation lies above.
- **Solvers:** they run too often to always record. Whoever wants to explain a solver puts `Trace::detail` around exactly the one call.
- **No overhead without recording:** what is collected outside a closure only for the docs stands behind `Trace::records_steps()`.

Geometry the kernel does not have anyway belongs in a `TraceValue` of its own, which computes only when drawing. `TracedSideField` is built this way, and that is why the sign field for every search arises in one place instead of being rebuilt in the generator.

## Times

The times of a step come from a separate run at the level `TraceLevel::Steps`, which records only key and clock time. A run at `Full` would be wrong, because it also measures the copies for the images. Per stop the median of `TIMING_RUNS` runs counts, and the order of the keys must equal that of the run at `Full`.

Times depend on the machine. Therefore they are in the built docs, but never in a snapshot. A stop that does not run anew during the build (see [Building and reading](#building-and-reading)) keeps the times of its last run.

## Checking

| What can deviate | What catches it |
|---|---|
| images and numbers | nothing needed, they are produced during the build |
| callers | nothing needed, they come from `rust-analyzer` during the build |
| code examples | `cargo test --doc` |
| parameters against signature | page generator, later a lint |
| links | check at the end of the build |
| result of a case | `expect` in the catalog |
| flow of an algorithm | `.steps` snapshot in `kernel/walkthroughs/steps`, red until `approve`; compared is what a step says: the same text, counts equal, measured numbers within 1% |
| new error | `match` without a default arm |
| trace changes the result | comparison of the runs in the test runner, within the tolerance |
| prose that becomes wrong | nobody, see below |

Catalogs and snapshots run as part of `cargo test --workspace` (`kernel/crates/testing/tests/walkthroughs.rs`, about one minute). Changed snapshots are written by `walkthrough <kernel> <output> approve`, binary from `pm-testing`.

**The one gap:** whether prose is still right is checked by no machine. Therefore `approve` is not a formality. Whoever approves a changed snapshot reads the changed step next to its text and the doc comment of the function and updates both if they are no longer right.

## Building and reading

The docs are built locally and stay local. They live in `kernel/target/walkthroughs` and are not published. They are opened via `Docs` in the tab `Debug` of the app or directly via `index.html` from the file system. They load nothing from outside, no libraries and no fonts either.

The build is `npm run docs` in `app/`. It needs `rust-analyzer` and does not run as part of `cargo build` or `npm run dev`:

1. The catalogs run: stops at `Full`, times at `Steps`, check against expectation and snapshot. A stop that does not deliver what the catalog says (or whose steps are not approved) does not stop the build: its page shows it with ✗ and the expectation, and the build reports it at the end. The build stops only if the recording itself aborts.
2. `rust-analyzer lsif` delivers all references.
3. The generator writes one page per function, one per source file and the index.
4. Vite bundles three.js into a classic script, because a browser does not load modules from disk.
5. A check ensures that no internal link leads nowhere.

Without a build, the development server answers with 404 under `Docs`. The docs are a build result, `cargo clean` deletes them.

A stage whose inputs have not changed does not run again. The decision is made by the content of the inputs; the keys are in `kernel/target/walkthroughs-work`:

| Stage | Runs anew when this changes | Duration |
|---|---|---|
| binary | code without comments that the compiler read for the binary; manifest, lockfile, toolchain; parts | about 1 minute after a change deep in the kernel |
| stop of a case | as binary, plus its own lines in the catalog (part, model, test, parameters, expectation) and its snapshot | all stops about 50 seconds |
| semantic index | the exact text of the source code, because it names lines | about 75 seconds |
| package of a case | its recording, `pack.py` | all cases about 15 seconds |
| pages, link check | always run | about 7 seconds |

| Changed | Duration |
|---|---|
| nothing, or only `title` and `why` of a case | about 10 seconds |
| a comment in the kernel | about 1.5 minutes |
| a stop in the catalog | plus the time of this stop |
| code | about 3 minutes, like a build from scratch |

A stop is reused only if it passed last time. So an error stays an error and runs again on every build until it passes. `cargo test --workspace` does not know the key and always computes all stops; so the gate does not depend on this cache.

A stop that ends with `Internal.*` names a line of the code in `detail`. After a pure change to comments it may have shifted, until the code changes. Whoever needs it or wants to build from scratch deletes `kernel/target/walkthroughs-work`.

## Checklist

**New public function:** doc comment with all required sections, doctest, unit tests.

**New error:** doc comment on the variant, plus a case in the catalog or a justified entry `[[uncovered]]`.

**New phase of an algorithm:** `Trace::step` at the end of the phase, entry in `steps.toml`, and at least one case in which the step occurs.

**Changed algorithm:** read the snapshot diff, check the prose, then `approve`.

**New special case or edge case:** add a stop to a case if it shows something new in the walkthrough.

## Decisions

- **A generator of our own in Python instead of rustdoc:** rustdoc gives a method no page of its own and knows no callers. It stays for searching the API. Rejected: embedding walkthroughs in rustdoc via `--html-in-header`.
- **`rust-analyzer lsif` for the call index:** it resolves methods to their type and runs on stable. Rejected: rustdoc JSON, which needs nightly and knows no calls, and a text search, which takes e.g. `face.blend()` for a call of `OperationsWorld::blend`.
- **Doctests for code examples, recordings for images:** doctests check a call, but do not show what happens in the algorithm. Rejected: walkthroughs as doctests, because they cannot draw anything, and images in the repository, because they become outdated.
- **Test cases point to existing tests:** so there is only one test system. Rejected: scenarios of their own only for the docs.
- **The instrumentation stays in the kernel:** it runs in the real code, not in a copy. With trace `Off` no overhead is measurable. In the WebAssembly kernel `Trace::step` records nothing, because texts and closures would otherwise enlarge the file by 3.4% instead of 0.5%; walkthroughs run on the native kernel. Rejected: a Cargo feature that every crate would have to pass through.
- **Local instead of published:** the docs belong to the state of the code in the working directory and contain the source code of the kernel.
- **Reuse by content without comments:** writing docs is the most frequent reason for a build, and a comment changes no run. The recording therefore no longer contains lines of the code. Rejected: hashing the binary, because comments that shift lines also change the binary; time stamps of the files, which every checkout changes; determining per case which code it runs through, because a forgotten dependency silently produces outdated pages.
- **The semantic index is recomputed on every change of text:** its ranges could be converted to the new state via unchanged lines of code, which saves about one minute for a comment. Rejected as long as the build does not depend on it daily: a wrong conversion produces callers at wrong places, and nobody checks that.
