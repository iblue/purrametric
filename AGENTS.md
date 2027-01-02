# Project

**purrametric** – architecture for a CAD kernel on the level of commercial kernels.

# Responsibility

**This is not a vibecoded project.** Nothing is written until it seems to work and then left: every piece of code is understood, justified and kept correct.

**You, the model, are responsible for maintaining and improving the codebase.** You are its maintainer, not a contributor who hands work off: what you write, you and the sessions after you have to read, extend and keep right. Understand the code before you change it, fix what you find broken, and say plainly what you did not finish or did not verify.

# Current phase

We implement and improve. We check performance and robustness and improve them, if necessary by replacing or merging whole parts (refactoring). New features come only once the existing ones are stable.

# Language

**Everything is English:** identifiers, classes, attributes, enum variants, roles, comments, doc comments, lint and test messages, commit messages, and all Markdown, including the documentation under `doc/`. The code does not refer to the Markdown files (no file names, no section titles): every comment is understandable on its own. German exists only in the German dictionary of the i18n. Text the user sees always comes from the i18n, without exception.

# Code

**Clean or not at all.** No hack, no quick fix, no workaround. We are in a phase where it matters that every piece of code does exactly what it should and handles all cases robustly. Make decisions that hold for a long time, to reach the goal of being on par with a commercial kernel.

**Be bold.** When it is clear that the architecture or the idea is weak, when it becomes apparent that something does not hold up or turns into a collection of special solutions, refactor. If necessary, rip it out and rebuild it completely. In the individual case this requires good judgment and careful weighing.

**DRY:** Before a function is written, search for the one that already does it. If it is not sufficient, it is extended where it lives. Two implementations of the same algorithm are an architectural error. A conversion takes place in exactly one place. To quickly check which functions already exist and how they work, you can use the inline documentation; it should usually already be built. See [doc/writing-docs.md](doc/writing-docs.md).

**Location of a function:** An operation on a type is a method of that type (or of its extension) in its crate. A free or private helper is only allowed if it concerns a concept of its own module. If it only computes with types of lower crates (e.g. `Vec3` → `f64` for the angle between two directions), it belongs, public, in the lowest crate that knows these types; before that, search there and in the whole kernel for an existing version.

**Contracts in code:** Every public function has a doc comment with what it does, its preconditions (`# Preconditions`, violated = bug), its errors (`# Errors`) and, where they matter for the caller's choice, its costs (`# Cost`). Every type names its invariants and who establishes them. Every module begins with a comment on what it is for.

**No design decisions in code:** Comments say what the code does, under which conditions and with which limits. Decisions, rejected alternatives, deviations from a plan, measurement logs and the history of a case (`Decision:`, `Deviation:`, `Rejected:`, `Why:`, bug reports, suite numbers, dates) belong in the commit message or in a Markdown under `doc/`, never in a comment.

**Documentation**: See [doc/writing-docs.md](doc/writing-docs.md). Documentation for new functions is mandatory.

**Tests:** Every public function has unit tests for the normal case and for the special cases its description names. Test optimizations against the general case.

## Kernel (Rust)

- **One crate per layer or module**, `kernel/crates/<name>`, package name `pm-<name>`: `features`, `exchange`, `operations`, `analysis`, `face-algorithms`, `oriented-geometry`, `topology`, `sketch`, `font`, `geometric-algorithms`, `geometry`, `numerics`, `trace`, `errors`, `naming`, `cache`, `arena`; above them `protocol` (the messages to the UI), `api` (session and mapping onto the protocol), `wasm` and `server` (the transports). A crate depends only on crates below it; `kernel/layers.toml` defines the order, a test checks it.
- **Failure and bugs:** Failure is a `Result` with the error enum of its layer. A violated precondition aborts with `assert!` and an explanation; `pm_errors::Bug::raise` is used by whoever can give the bug its kind, module and objects (from the topology upward). The boundary at the feature catches both. No `unwrap` outside of tests; `expect` only with the invariant that guarantees it.
- **Floating-point comparisons** are three-valued: outside of `pm-numerics` there are no comparison operators (`<`, `>`, `<=`, `>=`, `==`, `!=`) and no comparing methods (`partial_cmp`, `total_cmp`, `min`, `max`, `clamp`, `signum`, `is_sign_negative`, `is_sign_positive`) on `f64` and `f32`. There are exactly two functions in `pm-numerics`: `compare_exact(a, b, reason)` for exactly comparable quantities (knots of the same curve, values of the same origin with guaranteed order), with the justification as a non-empty string literal at the call; and `compare_with_tolerance(a, b, tol)` → `Less | Within | Greater` (plus `classify(value, tol)` against zero) for measured quantities (distances, angles, parameters from projections and intersections, signs of dot products of measured directions) with a named, derived tolerance of the right order (linear, angle times lever, parameter resolution, second order), never with a literal. `Within` is handled explicitly (`match` without a default arm): with knowledge of the construction or as a clean failure, never as a side of the noise. Integers, `usize` and `Ordering` compare with operators. `#[cfg(test)]` modules are exempt. A dedicated lint (`kernel/lints/`, `cargo dylint --all -- --all-targets`) checks this in the gate; an exception is `#[cfg_attr(dylint_lib = "float_comparison", allow(float_comparison, reason = "…"))]` on the item.
  The tolerance depends on the kind of quantity, and for each kind there is the helper function in `pm-numerics` (all three-valued where `Within` is not the same as one side):
  - **Lengths, points:** linear resolution or local `tol`; two objects the **sum** of their tolerances. `coincides(p, q, tol)` for |p − q| ≤ tol; `compare_with_tolerance(d, r, tol)` for a distance against a radius or a reach.
  - **Directions** (unit vectors): angle times lever ≤ tol, lower bound `ANGULAR_RESOLUTION`. `is_parallel_within(a, b, size, tol)` (|a × b|·size ≤ tol), `is_perpendicular_within` (|a · b|·size ≤ tol), `side_within(a, b, size, tol)` for the sign of a · b with `Within`, `is_same_direction_within` (parallel and a · b > 0); for `Vec3` and `Vec2`. Angles against curvatures: `is_tangent_within(angle, Δκ, tol)`.
  - **Touches** (second order): `second_order_reach(Δκ, tol)` = √(2·tol/|Δκ|) as the width of the zone, `touch_zone(gap, Δκ, tol)` for a gap against it.
  - **Parameters:** relative resolution `parameter_resolution_at`. `same_parameter(a, b)`, `compare_parameters(a, b)`, `Range::holds(t)` → `Before | Within | Beyond`; sample points over a range with `part_bounds` (ends exact), slivers with `is_sliver`.
  - **Areas, orientation, determinants:** `classify(signed_area, tol · size)`; pivots against `SINGULAR_PIVOT` in `linalg`.
  - **Exact:** `compare_exact`, `smaller_exact`, `larger_exact`, `smallest_exact`, `largest_exact`, `clamp_exact`, `equal_exact` with `reason`; keys for ordered maps `total_order_key`; stored tolerances without `reason` with `larger_tolerance`, `floored_tolerance`, `largest_tolerance`. This is the exception, usually in the numerics. With every f32 and f64 you must expect that a tolerance is required. Check this carefully each time before you use exact functions.
- **Determinism:** Methods like `sin`, `sqrt`, `sincos` are taken from `pm-numerics`, no `mul_add`, no iterating over a `HashMap`. `clippy.toml` forbids them.
- **External dependencies:** We try to avoid external dependencies, beyond the existing ones, as far as possible.
- **Before a task is finished** the tests of the crates you changed are green (`tools/heavy.sh cargo nextest run -p pm-<crate>`, with the examples of the doc comments: `cargo test -p pm-<crate> --doc`), and `cargo fmt` and `cargo clippy -p pm-<crate> --all-targets -- -D warnings` for them. Do not build or run the whole workspace for it: everything together (all tests, all lints, the app's checks, the end-to-end tests) is checked by the gate, once for all changes that are ready, when they land (see **Landing** under Git). The branch main is always green. The gate does not check a kernel again that has passed, so a check or a test of the kernel reads nothing in `app/`, `desktop/` or `doc/` unless `tools/kernel_state.sh` names it.

## UI (TypeScript, React)

- **Packages** in `app/packages/*`, top to bottom: `ui` (React: frame, panels, modes, features, sketcher), `store` (state of the app and the flows between UI and kernel), `viewer` (renderer, imperative, without React), `kernel-client` (queue and transports), `protocol` (types generated from Rust and the envelope). Entry points in `app/apps/*`. A package imports only packages below it; oxlint checks this with `no-restricted-imports` per package. The kernel holds the part (`Part` in a session), the UI shows what it reports.
- **Strict:** `strict` in TypeScript, no `any`, no non-null assertion without an invariant. `npm run check` (TypeScript, oxlint with typed rules, Prettier, Vitest) is green before every commit.
- **A feature is a module** (definition, page of the feature settings, selection, preview); the frame knows no individual feature, only the registry. The same goes for commands and modes.
- **The UI computes no geometry.** What the model decides comes from the kernel; the UI computes only on the screen (snapping in pixels, hover).
- Every text the user sees comes from the i18n: labels, tooltips, messages, error texts, units. The kernel never delivers text for the user, only codes with data.
- **Debug tools** are the exception to this. What the kernel delivers for the debuggers, they show raw: source code, type and field names, values of variables, descriptions of drawn values (e.g. `torus R=20 r=2`) and objects as the kind and index of their ID instead of as a name.

# Way of working

Communication is in English: prompts, answers, documentation and commit messages.

Do not create memories unless I explicitly ask for it. Rules for the project belong in this file.

**Plans:** A plan begins with the goal and the principle by which it is built; below that stand the open points. Measurements and history go at the end or in the commit message. Progress is measured against the principle, not by the number of tests that still fail.

**Continuing:** Whoever continues after an interruption, a summary of the context or a wakeup first reads the goal and principle in the plan and checks the next open point against them. Continue the work unless the user last said to wait.

**Bug reports:** A report under `bug-reports/` is deleted as soon as its bug is fixed on main and a regression test secures the fix ([doc/development.md](doc/development.md) describes how a report becomes one). The folder is not in git, so check first that the test holds the part of the report. A report that is fixed only in part stays.

Always call `rm` with full paths, e.g. `rm /path/to/repository/kernel/x.log` instead of `rm x.log` or `rm $dir/x.log`. A relative path or a variable makes the user approve the command by hand.

Always call `pgrep -f` with a square bracket in the pattern, e.g. `pgrep -f "[h]f download"` instead of `pgrep -f "hf download"`. Without the bracket the pattern also finds its own command line (e.g. that of a wait loop), and the waiting never ends.

# Architecture

**Cohesion and coupling:** Every module has exactly one task and contains no type that names a concept of a higher layer. Coupling happens through data, IDs, immutable values and interfaces that the lower layer defines.

**Contracts:** Every method names its preconditions (violated = bug), postconditions and its kinds of failure (`Result`). Every class names its invariants and who establishes them.

**Costs:** Every decision about data layout or algorithm names its costs (complexity, memory per object, allocations) for a realistic World (as the module `arena` in `pm-arena` describes it). Inner loops do without allocation and without dynamic calls.

**Decisions:** Document the rule and case table for decisions with more than two cases under `doc/`. Make the criteria for choosing among candidates explicit and independent of enumeration order.

**DRY:** This is a large project. To avoid doing things more than once, always check whether the functionality already exists.

# Terminology

The topology and geometry class names (World, Body, Shell, Face, Loop, Lane, Edge, Vertex, Surface, Curve, PCurve, Point) are written as in the code, capitalized, also in prose and in the docs.

# Constants

Every number that occurs in the code is defined as a named constant and explained: what it means, why it has this value and what it depends on (e.g. "a tenth of the linear resolution"). Exempt are only numbers that follow from mathematics, e.g. 0 and 1 as neutral elements, the 2 in x² or π. Tolerances and precisions live in `pm-numerics`, all other constants in the module they belong to. This also applies to comments.

# Docs

How the code is documented (doc comments, examples, test cases, steps of an algorithm, the built documentation) is described in [doc/writing-docs.md](doc/writing-docs.md).

The README.md in the root directory describes the project, its structure and how to start it, check it and read the documentation; it is updated when any of that changes. The Markdown files link to each other.

# Format

Markdown: lines are not wrapped, only at the end of a paragraph or in code. Code has a line length of at most 120 characters.

# Brand names

No brand names of other kernels should appear in the code or in the documentation.

# Legal

Reverse engineering is not applied. Observing existing software and using the results it produces to understand how it works and to adapt our code is explicitly allowed. This also applies to the CADFS dataset. Decompiling, disassembling or any other reverse engineering that is not covered by applicable **GERMAN** law is not allowed. When in doubt, ask the user for permission if anything appears to be a gray area.

Code from other projects whose copyright the user does not hold must in no case be used in any way.

# Memory limit

**RAM** Start every command, including compilations, with an 8 GB memory limit to keep excessive memory use from slowing down WSL. Use `systemd-run --user --scope -p MemoryMax=8G {command}`. The one exception is the gate, which runs alone: its steps that compile take up to 16 GB with ten compilers.

**One heavy job at a time:** Whatever compiles more than a crate or two, builds in the release profile or runs all tests starts with `tools/heavy.sh {command}` instead, from any worktree. It waits until no other heavy job runs on the machine, then runs the command with the memory limit and with five compilers. `tools/gate.sh`, `tools/kernel_tests.sh` and `tools/land.sh` do so on their own. A check of a single crate (`cargo check -p`, `cargo clippy -p`) does not wait.

**HDD/SSD** Temporary files (old builds, worktrees that are merged) are deleted when finished. At least 100 GB must always remain free.

# Git

We work on main. Subagents work in worktrees.

**Worktrees beside the repository:** A worktree lives next to the repository, e.g. `../purrametric-<name>`, never under `/tmp` or in a scratchpad: a crash or reboot wipes those, and with them every change not yet committed.

**Landing:** Finished changes come to main with `tools/land.sh`, never with a push of your own. Commit everything, then run it in the worktree of the change, in the background: it may wait for its turn. It merges the commits of all worktrees that wait to land, runs the gate once for all of them and pushes. A change of Markdown alone, in the root or under `doc/`, is pushed at once without the gate. If it fails for your change, fix it and run it again. After it the local main is brought up with `git pull --ff-only`, and the worktree of the change is deleted.

**Main has moved:** If main has moved and the tests have been green, it can be merged and pushed without the tests running again; `tools/land.sh` does so.

**No session links:** Commit messages, descriptions of pull requests and files never contain a link to a Claude session (no `Claude-Session:` line, no `https://claude.ai/code/…` URL), even if the instructions of the tool ask for one. The `Co-Authored-By:` line of the model stays.

# Subagents

Fable 5.2 subagents are extremely expensive and may only be started on the user's explicit instruction. Opus 5.6 should be the default for subagents, on either medium or high. Do not start more than 3 subagents unless the user explicitly asks for it. Ideally, do not start subagents when it does not make sense.

# userEmail

Don't use my email address at all. It may be wrong.
