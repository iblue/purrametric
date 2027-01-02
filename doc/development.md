# Development

How the repository is laid out, what it needs, and how to start it, check it and build its documentation. The overview of the project is the [README](../README.md), the rules for code are in [AGENTS.md](../AGENTS.md).

## Layout

```text
kernel/                 Rust workspace, one crate per layer (kernel/crates/<name>, package pm-<name>)
  layers.toml           allowed dependencies between the crates, checked by a test
  lints/                the kernel's own lints for Dylint (float_comparison), with their own nightly toolchain
  parts/                part tests: <name>.part.json, <name>.test.toml (expectations), <name>.snap.json (snapshot)
app/                    npm workspace of the UI
  packages/ui           React: frame, panels, modes (sketch, SubD), features, sketcher, debug tab
  packages/store        state of the app and the flows between UI and kernel, state of the debugger
  packages/viewer       3D view in WebGL 2, without React
  packages/kernel-client queue and transports to the kernel, DAP client of the debugger
  packages/protocol     types of the messages generated from Rust, and their envelope
  apps/web              the web app that puts everything together; server/ contains the debug bridge, the part tests and the docs for Vite
  apps/desktop          the page of the desktop app: the same UI, with the kernel in the desktop app's process
  public                the files every app serves as they are: the bundled fonts with their licenses
  e2e                   end-to-end tests with Playwright
desktop/                the desktop app (Tauri 2), a Cargo workspace of its own: the shell, its configuration, icons and packaging
.github/workflows       desktop.yml builds the packages of the desktop app on every system; a tag `v<version>` releases them
doc/features.md         what the kernel and the UI can do, feature by feature
doc/writing-docs.md     how the code is documented (English)
doc/ui                  documentation of the UI (English), e.g. the Command Toolbar and the rules for the icons
tools/walkthroughs      builds the documentation of the kernel from code, catalogs and recordings
tools/float_comparisons.py counts the messages of the lint float_comparison per crate
tools/build_kernel_tests.sh builds the kernel's tests and runs none, the largest crate before all others
tools/kernel_tests.sh   runs the kernel's tests and the examples of its doc comments side by side
tools/heavy.sh          runs a heavy command (a large build, all tests) once it is its turn on the machine; its tests: cd tools && python3 -m unittest test_heavy
tools/gate.sh           the gate: every check a change passes before it goes to main; its tests: cd tools && python3 -m unittest test_gate
tools/kernel_state.sh   names the state of everything the gate's checks of the kernel depend on; its tests: cd tools && python3 -m unittest test_kernel_state
tools/land.sh           lands the commits of all worktrees that are ready, with one run of the gate, and documents alone without it; its tests: cd tools && python3 -m unittest test_land
tools/package.sh        builds the packages of the desktop app for every target of the machine
tools/notices.py        writes the licenses a package of the desktop app carries; its tests: cd tools && python3 -m unittest test_notices
```

The layers of the kernel from top to bottom: `features`, `exchange` (reading and writing STEP and STL), `operations`, `analysis`, `face-algorithms`, `oriented-geometry`, `topology`, `sketch`, `subd` (the control cage of a SubD, its operations and its surface), `font` (TrueType fonts for texts in the sketch), `geometric-algorithms`, `geometry`, `arena`, `errors`, `naming`, `numerics`, `cache`, `trace`. Above `features` is `assembly` (the assembly document: definitions, components, occurrences, mates and their solve, patterns and mirrors of components, exploded views, the bill of materials), and above it `fwpart` (the translation of the part and assembly files of the earlier application into parts and assemblies, feature by feature; see [doc/fwpart-compatibility.md](fwpart-compatibility.md)). Above them are `protocol` (the messages to the UI), `api` (session and mapping onto the protocol), the transports `wasm` and `server` and the tests `testing` (part tests and library).

The kernel runs either as WebAssembly in a web worker, natively behind a local HTTP server (`pm-server`), or natively inside the desktop app (`desktop/`). The UI speaks the same protocol with all three; the two native ones host their sessions the same way (`pm_api::host`). How the desktop app is built and packaged is in [doc/desktop.md](desktop.md), what the UI does when a request ends the kernel in [doc/kernel-restart.md](kernel-restart.md).

## Prerequisites

- **Rust** via [rustup](https://rustup.rs). `rust-toolchain.toml` fixes the version; rustup installs it together with Clippy, rustfmt and the target `wasm32-unknown-unknown` on the first call of `cargo`.
- **Node** 26.12.1 (`.tool-versions`) with **npm** 12.2.1 (`packageManager` in `app/package.json`).
- **gdb** version 14 or later (with support for the Debug Adapter Protocol), for the debug tab and for the test of the kernel's pretty printers (in the kernel's test run).
- **Python 3** for `npm run docs` and `tools/float_comparisons.py`.
- **cargo-nextest** for the kernel's test run: `cargo install cargo-nextest@0.9.146 --locked`.
- **Dylint** for the kernel's own lints: `cargo install cargo-dylint@6.3.1 dylint-link@6.3.1 --locked`. rustup installs the toolchain of the lints (`kernel/lints/*/rust-toolchain.toml`, nightly) on the first call.
- **hf** 2.3.0, the command-line tool of Hugging Face from the Python package `huggingface_hub` (`pip install huggingface_hub==2.3.0`), only for downloading the library (`pm-testing library fetch`).

For the desktop app, in addition:

- **Tauri CLI** 2.13.1: `cargo install tauri-cli@2.13.1 --locked`.
- On **Linux** the libraries of the webview and the tools of the packages (on Debian and Ubuntu: `sudo apt-get install libwebkit2gtk-4.1-dev build-essential file libxdo-dev libssl-dev libayatana-appindicator3-dev librsvg2-dev pkg-config`), for Flatpak `flatpak` and `flatpak-builder`, for Snap `snapcraft` and LXD, in whose container it builds (`sudo snap install snapcraft --classic`, `sudo snap install lxd`, `sudo lxd init --auto`, `sudo usermod -aG lxd $USER` and a new login), for the icons `rsvg-convert` (`librsvg2-bin`).
- For the **Windows targets on Linux** (cross-compiled): `cargo install cargo-xwin@0.25.0 --locked`, `sudo apt-get install clang lld llvm nsis`, and the Rust targets (`rustup target add x86_64-pc-windows-msvc i686-pc-windows-msvc aarch64-pc-windows-msvc`; the script adds them itself). cargo-xwin downloads the C runtime and SDK of Microsoft on its first build, under Microsoft's license.
- On **Windows** the build tools of Visual Studio with the compilers for x64, x86 and ARM64; WebView2 is part of Windows 10 and 11.
- On **macOS** the command-line tools of Xcode.
- On **FreeBSD** `webkit2-gtk_41`, `gtk3`, `libsoup3` and `pkgconf` from the packages.

Install the dependencies of the UI once:

```sh
cd app
npm ci
```

## Starting

All commands in the directory `app/`.

**With the kernel as WebAssembly** (as in the finished product):

```sh
npm run dev
```

This builds the kernel into `apps/web/kernel/pm_wasm.wasm` and starts Vite. The app then runs at the address Vite prints (usually http://localhost:5173).

**With the native kernel**, e.g. to watch it in the terminal:

```sh
npm run dev:native
```

This starts `pm-server` (port 7001) and Vite together; the pages of this Vite talk to the native kernel without further ado. A page can also choose the kernel itself: `?kernel=worker` takes the WebAssembly kernel, `?kernel=http` the native one. Port 7001 must be free; otherwise the kernel exits with a message, and the development server aborts with it, also under `--debug`. The server logs every request in the terminal. If the boundary of a feature catches a bug of the kernel, it writes a reproduction file to `/tmp/purrametric-bugs` instead of ending the session.

For a stable test build without hot reloading use `npm run dev:native -- --built`. Both this preview and the development server accept reports from **Report a bug** in the title bar. The report captures a draft even before the user accepts it and is saved to `bug-reports/` in the serving worktree. Only expose the server on a trusted network. Production builds omit this endpoint.

**With the debugger:**

```sh
npm run dev:native -- --debug
```

This builds the kernel without optimization (Cargo profile `debugging`) and lets Vite start the `pm-server` under gdb. In the app the tab `Debug` shows the kernel: at first it runs. To stop it, you open a file via the path field below the 3D view (relative to `kernel/`, e.g. `crates/api/src/session.rs`, Enter), click on a line number to set a breakpoint, and trigger an action in the app that executes this line; the first line of `Session::handle` in this file runs on every request. Then there are Continue (F5), Pause (F6), Step Over (F10), Step Into (F11), Step Out (Shift+F11), call stack and variables. Pause (F6) stops the kernel where it is waiting right now.

Breakpoints survive a reload of the page and a restart of the development server: the debug bridge stores them in `app/apps/web/.debug/breakpoints.json` (ignored by git) and sets them at startup, before the kernel runs. While the kernel runs after a step, the last stop stays in the left column (dimmed) until the next one has finished loading; expanded variables stay expanded across stops as long as their names lead to them.

The debug tab has an inspector, also without a running debugger: for the selected face, edge or vertex of the model it shows what the kernel knows about it (IDs, name, geometry with its data, loops and lanes, tolerances), and the 3D view shows the object with its tessellation (the triangles of a face, the points of an edge).

gdb shows common types of the kernel readably even before expanding them, with pretty printers that the debug server embeds in its binary (`kernel/crates/server/gdb/printers.py`): a name as its text (formatted by the kernel, as in the log), an arena as the number of its objects and the objects by ID (`VertexId(3) = …`), a `PersistentMap` as its entries, an ID as `FaceId(3)` and `Vec2`/`Vec3` as coordinates.

Variables of the types the kernel can draw (vector, Curve, PCurve, Surface, World, State, the handles of Body, Face, Edge and Vertex and the IDs of all objects of the topology) have an eye in the list of variables: a click draws them in the 3D view, each in its color, even a World in the middle of an operation. A `Vec3` is point and vector at once in the kernel and is therefore drawn as an arrow from the origin, the tip marked as a point. A `PCurve` without its surface lies in its parameter plane (u along x, v along y, z = 0). An ID (e.g. `EdgeId(16)`, also as the key of a map) is drawn in the first World among the variables of the selected frame, described with ID and name. If the mouse pointer rests on something drawn, a card shows which variable it is and which object (ID and name) the shape represents. The Command Toolbar of the debug tab hides the model on request so that the drawn variables can be seen alone. Drawn variables are redrawn on every stop and for every selected frame. For this, gdb calls functions of the debug server in the stopped kernel (`pm_server::debug`).

The source is highlighted as Rust. If the mouse pointer rests in the source of the selected frame on a variable or a field (e.g. `self.curve`), a card shows its type, its value with its members and, for a variable, where it is declared; a click on the declaration jumps to its line. Variables made of bytes (`Vec<u8>`, `&[u8]`, `[u8; N]`) have a `T` in the list: a click shows their content as text (UTF-8, invalid bytes as `\xNN`, at most the first 4096 bytes), read anew on every stop. Both are provided by two gdb commands that the debug bridge loads into gdb (`app/apps/web/server/gdb-commands.py`). The left column and the source can be resized by dragging their edges (or with the arrow keys when the edge is focused); the sizes survive a reload.

**Production build:**

```sh
npm run build
```

The result is in `apps/web/dist`.

**The desktop app,** in the directory `desktop/`:

```sh
cargo tauri dev        # the app with the page from its development server (port 5174), which reloads on changes
cargo tauri build      # the app and the installers of this machine, in release (links in about 6 GB of memory)
```

`cargo tauri dev` starts the development server of the page (`npm run dev --workspace @purrametric/desktop`) and the app, whose kernel runs in its process in the dev profile; the app's log (the version, the directory of reproduction files) goes to the terminal. Parts, fonts and settings are kept by the webview in the storage of the system's webview under the app's identifier (`de.purrametric.Purrametric`); reproduction files of bugs go to `bugs/` in the app's data directory (`~/.local/share/de.purrametric.Purrametric` on Linux, `%APPDATA%\de.purrametric.Purrametric` on Windows, `~/Library/Application Support/de.purrametric.Purrametric` on macOS).

**The packages of the desktop app** for every target the machine builds, into `dist/desktop/<version>/` with `SHA256SUMS.txt`:

```sh
tools/package.sh                                        # every target and format of this machine
tools/package.sh --list                                 # which those are
tools/package.sh --target linux-x86_64 --format deb     # one target, one format
```

Linux builds AppImage, DEB, RPM, Flatpak, Snap and tar.gz of its processor, and Linux x86_64 also an NSIS installer and a portable ZIP for each Windows target (x64, x86, ARM64), cross-compiled; Windows x64 builds the same Windows packages and an MSI for x64 and x86; macOS builds a DMG for Apple silicon, for Intel and a universal one; FreeBSD builds a tar.gz. Which target is built where, and why, is in [doc/desktop.md](desktop.md). The workflow `.github/workflows/desktop.yml` runs the script on one runner per system and gathers the packages with one list of checksums; it runs only when started by hand. The icons of the app are generated from the UI's logo by `desktop/icons/generate.sh`.

## Checking

Every check a change passes before it goes to main runs with one command, from anywhere in the repository:

```sh
tools/gate.sh
```

First it compiles, one step after the other so that one build at a time holds memory: `cargo fmt`, `cargo clippy`, the kernel's own lints over the native and the WebAssembly target, and the kernel's tests (`tools/build_kernel_tests.sh`, which builds those of the largest crate before all others, because they take most of the memory of a job by themselves); beside that run the checks of the app (`npm run check`). Then `tools/kernel_tests.sh` and `npm run e2e` run side by side. The end-to-end tests use the debug server that the build of the tests made (`PM_SERVER_PROGRAM`), so the kernel is not built again for them. Every step has a memory limit of its own: 16 GiB for one that compiles, which runs ten compilers side by side, 8 GiB for the tests of the kernel and 6 GiB for any other. The gate prints a line when a step ends, then the summary of every step that passed and the whole output of every step that failed, and fails if one failed.

**A kernel that passed is not checked again.** What the checks of the kernel (`fmt`, `clippy`, both `dylint`, `build`, `kernel-tests`) say depends on the kernel alone, so the gate remembers the states in which they all passed and skips them when it meets one again, e.g. for a change of the UI or of the documentation. Only `build` still runs, for the server of the end-to-end tests; it has nothing to do where the kernel was built before. The checks of the app and the end-to-end tests always run.

| State of the kernel | What the gate runs |
| --- | --- |
| never passed on this machine, or a check of it failed | everything |
| passed, in whatever worktree, committed or not, also if the app failed in that run | `app-check`, `build`, `e2e` |
| changed while the gate ran | everything; the run is not remembered |

The state (`tools/kernel_state.sh`) is a key over all files that git does not ignore, except `app/`, `desktop/`, `doc/`, `.github/` and the Markdown files beside them, and over the versions of the tools. The generated types of the protocol (`app/packages/protocol/src/generated`) belong to it, because a test of the kernel writes them. **If a check or a test of the kernel is to read anything else in the folders left out, add it to `READ_IN_APP` in the script first**; otherwise a change of it goes unchecked. The states stand in `kernel-states-passed` in the repository's git directory; the gate runs everything once that file is deleted.

### One heavy job at a time

Builds of several worktrees at once take the memory of the machine and make each other slower. `tools/heavy.sh <command>` therefore runs one heavy job at a time on the machine: it waits for its turn, in the order in which the jobs came, and for 20 GiB of free memory, then runs the command with at most 8 GiB and five compilers. A job that needs more says so (`--memory 16`) and waits until that much is free besides the 12 GiB that stay so; it sets the number of its compilers itself (`CARGO_BUILD_JOBS`). The gate and `tools/kernel_tests.sh` are heavy jobs on their own; call it for any other large build:

```sh
tools/heavy.sh cargo nextest run -p pm-operations
```

The turn is the lock of the file `/tmp/purrametric-build.lock`; `flock /tmp/purrametric-build.lock <command>` takes the same turn.

A machine with room for more says so itself, in a file that is not part of the repository. Each job needs 8 GiB besides the 12 that stay free, and should have five processors:

```sh
mkdir -p ~/.config/purrametric && echo 3 > ~/.config/purrametric/heavy-jobs   # up to three heavy jobs at a time on this machine
```

The gate runs alone on every machine (`--alone`): the end-to-end tests wait for the pages they drive and get slower beside other jobs, and its steps that compile take 16 GiB, so it waits for 28 GiB of free memory.

### Landing changes on main

```sh
tools/land.sh      # in the worktree of the change, with everything committed
```

It marks the commits of the worktree as ready and waits for its turn. The landing whose turn it is merges everything that is ready by then in the worktree `../purrametric-land`, runs the gate once over the result and pushes it. So of several changes that wait, the first landing takes them all, and the other calls find theirs on main.

| Case | What happens |
| --- | --- |
| The change holds only Markdown in the root or under `doc/` | it is merged with main and pushed at once, without the gate and without waiting for its turn |
| The gate passes | everything in it is pushed; every call ends with 0 |
| The kernel, with everything merged, is in a state that passed | the gate skips its checks (see above); the rest as in the other cases |
| The gate fails for several changes | the caller's change runs alone: pushed if it passes, else the call fails; every other one then lands or fails alone on its own turn |
| The gate fails for one change | nothing is pushed, the call fails |
| A change conflicts with main | the call fails: merge main into it first |
| A change conflicts with another one that is ready | it waits for the next landing |
| Main moved while the gate ran | main is merged in and pushed without a second gate |

The changes that are ready are refs under `refs/ready/` (`git for-each-ref refs/ready`); a call that ends takes its own away.

### The checks one by one

Kernel, in the directory `kernel/`:

```sh
cargo fmt --all -- --check
cargo clippy --workspace --all-targets -- -D warnings
../tools/kernel_tests.sh
cargo dylint --all -- --all-targets
cargo dylint --all -- -p pm-wasm --target wasm32-unknown-unknown
```

`cargo dylint --all -- --all-targets` runs the own lints from `kernel/lints/`, also over binaries, benches and examples (builds of tests stay excluded). `float_comparison` reports comparisons of floating-point numbers outside `pm-numerics`; it warns until a crate has no message any more and forbids it there. `python3 tools/float_comparisons.py` counts the messages per crate (`--places` lists them). The UI tests of a lint run in its directory with `cargo test` (e.g. in `kernel/lints/float_comparison/`).

`cargo nextest run --workspace` runs all tests of the kernel, each in a process of its own and as many side by side as the machine has processors; the integration tests of `pm-testing`, which hold the longest tests, start first (`kernel/.config/nextest.toml`). nextest does not know the examples of the doc comments; they run with `cargo test --workspace --doc`, one crate after the other on about one processor. `tools/kernel_tests.sh` runs both: it builds the tests and the libraries once (`cargo nextest run --workspace --no-run`), then runs the tests and the doc tests side by side, against that build, so that the doc tests take the processors the tests leave free instead of running after them. It shows the output of the tests as they run and that of the doc tests at the end, and fails if either fails. It is a heavy job and waits for its turn. `cargo test --workspace` checks both together and stays valid, but runs one test binary after the other, and each waits for its longest test: on 16 processors the tests take about 4.5 minutes this way instead of 2.

The test run also runs all part tests, spread over all processors; none may fail. Changed tests pass and are listed. Individually and with approval:

```sh
cargo run -p pm-testing                     # all part tests: verdict, runtime, failures and changes
cargo run -p pm-testing -- extrude/blind    # only the tests in extrude/blind/ (or the test of this name)
cargo run -p pm-testing -- approve          # writes the snapshots of the changed tests (never the failed ones)
cargo run -p pm-testing -- approve <name>…  # also the named ones that fail only on counters above the tolerance
cargo run -p pm-testing -- --jobs 1         # one test after the other instead of one per processor
```

`run`, `approve` and `step` run as many tests side by side as the machine has processors (`--jobs <n>` chooses another number). The verdicts do not depend on it, the times do: tests that run side by side share the machine. The sum of the times in the last line is therefore only comparable between runs with `--jobs 1`, and `--perf` always runs one test after the other.

Besides the parts, the tests of the intersection of two faces (SSI tests) run under `kernel/parts/ssi/`: every `<name>.ssi.toml` describes two sheets of one face each (surface, polygon in (u, v), facing) and optionally points `through`; the runner intersects the faces individually and records result and counters in `<name>.snap.json`. Besides its expectations, every SSI test checks what holds for every pair: symmetry (b with a gives the same as a with b), mirroring (the mirror images of both faces at the plane x = 0 give the mirror image of the result) and divisibility (the halves of the region together give the whole). The format is in the module comment of `crates/testing/src/intersection.rs`. `run`, `approve` and the filters apply to both kinds.

A filter is the whole name of a test or a directory of tests (`extrude` or `extrude/` for everything below), never just the beginning of a name: `extrude/blind/b` does not match `extrude/blind/box`. If a filter matches no test the command takes, the command ends with status 2 and names the filter instead of reporting an empty run.

A test can have a budget: `[budget]` with upper limits for counters (`surface_evaluations = 20000`, name of the counter in snake_case, sum over the test) and times (`[budget.time_ms]` with `"Fillet 1" = 30` per feature of a part test, `time_ms = 12.0` for the intersection of an SSI test). A counter above its limit makes the test fail everywhere. A time is checked only on request, with `--perf` in the release build (`cargo run --release -p pm-testing -- run --perf`, on a machine on which nothing else runs), as the median of 5 runs without trace, and fails only 15% above the budget; times below 10 ms are not checked. Without `--perf` every time is measured once and reported against its budget (`over budget`) without the test failing: the verdict before a commit does not depend on the load of the machine. `run` names time and budget per test. A budget is never approved but changed in the file of the test.

The last line of `run` names the sum of the feature times of all part tests of the run (without trace, measured once), the measure of a whole run.

The time and the counters of every single intersection are measured by `calls`: it builds the part of every part test once with the trace at the level `Calls`, at which every call of an intersection of two surfaces and of a curve with a surface is a span with the kinds of both objects and the path of the search, and measures it on the monotonic clock of the trace (the load of other processes is included; report times together with the load). Per kind it names count, sum, median, p95 and maximum, the calls above the target of a call (20 ms for two surfaces, 5 ms for curve × surface) grouped by kinds and path, and the slowest calls with test, feature and counters. It does not judge; all part tests take about 20 s. `calls` does not take SSI tests; a filter that matches only those matches no test for `calls`.

```sh
cargo run --release -p pm-testing -- calls                 # all part tests, the 10 slowest calls per kind
cargo run --release -p pm-testing -- calls --worst 30 bugs # the tests under bugs/, the 30 slowest
cargo run --release -p pm-testing -- calls --json > a.json # every call as JSON, to compare two runs
```

Where the time of a feature goes is shown by `phases`: it builds the part of every part test once with the trace at the level `Spans`, at which every phase of the kernel is a span (the Boolean with the table of the arrangement, the events of a pair, the intersection of two faces, imprinting, classifying and assembling; phase B of the blend with the blend of an edge, a piece, the change of supports and the path beyond; crossings, intersection and coincidence of two faces, fits, PCurves, the merging of faces and the check at the end of a feature). Over all features and per kind of feature (the name without number, e.g. `Fillet`) it writes the phases as a tree of the paths of their spans: per path, how often it was entered, the inclusive time, the exclusive time (the inclusive one without the spans directly inside it) and its share of the time of the features. The exclusive times add up to the time of the features; where slots of a parallel phase ran side by side, the exclusive time of the span around them is negative, by the time that saved. The times are those of the level `Spans`, with the load of the machine. It does not judge; all part tests take about 40 s. `phases` does not take SSI tests.

```sh
cargo run --release -p pm-testing -- phases                 # all part tests, the tables over all features and per kind
cargo run --release -p pm-testing -- phases fillet          # only the tests under fillet/
cargo run --release -p pm-testing -- phases --json > p.json # every path per kind as JSON
```

How long the parts take as a whole is measured by `open`: it opens the part of every part test as the UI does, one request per part from its bytes to the bytes of the reply (reading the file, regenerating every feature, tessellating at a chord of 0.0625 mm and an angle of 0.2 rad, encoding the views), each in a session of its own and one part after the other, three times by default. It writes per part the median and the beginning of the checksum of the reply, then the sum over the parts, their median, 90th and 99th percentile and largest, and the sum of every run. A change that only makes the kernel faster leaves every checksum as it was. Times are meaningful only for release builds on a machine on which nothing else runs; instructions counted with `perf stat` do not depend on the load. What the speed of opening a part should be, where it stands and what is open is in [doc/performance.md](performance.md).

The time all parts take to build side by side (read the file, regenerate every feature, without checks or tessellation) is measured by `build`, on `--jobs` threads (by default one per processor), the parts starting in the order of two cost estimates known before building (the number of features and the size of the file). It writes the wall time, the sum of the times of the parts, the time the last thread ran beyond the mean (the tail) and the slowest parts. Instructions counted with `perf stat` on `--jobs 1` with `PM_THREADS=1` (the whole kernel on one thread) are the measure that does not depend on the load of the machine. The release profile links the whole kernel as one unit and builds it for the processor of the machine (`lto = "fat"`, one codegen unit, `target-cpu=native` for `x86_64-unknown-linux-gnu`; the build for the browser is not affected), which makes a release build of `pm-testing` take about ten minutes, and the binary runs only on the same kind of processor. For a quick build, `CARGO_PROFILE_RELEASE_LTO=off CARGO_PROFILE_RELEASE_CODEGEN_UNITS=16 RUSTFLAGS=` in the environment of the build leaves both out; compare instruction counts only between binaries built the same way.

```sh
cargo run --release -p pm-testing -- build                       # all part tests on every processor
cargo run --release -p pm-testing -- build --jobs 1 --json       # one thread, every part with its time and start
```

```sh
cargo run --release -p pm-testing -- open                        # every part test
cargo run --release -p pm-testing -- open --runs 5 fillet        # five runs over the tests under fillet/
cargo run --release -p pm-testing -- open --json > o.json        # every time and checksum as JSON, to compare two builds
```

How long the check of interference and a step of a moved mechanism take on an assembly file is measured by `assembly_bench`, a binary beside the runner. It prints the median and the largest time, the work (the pairs the Boolean classified, the evaluations of surfaces, the steps of Gauss-Newton), which does not depend on the machine, and a checksum of the result, by which two builds compare: a change that only makes the kernel faster leaves it as it was. `RUNS` sets the number of runs, `LIST=1` prints every pair or pose, and `PM_THREADS=1` runs on one thread, as the kernel in the browser does.

```sh
cargo run --release -p pm-testing --bin assembly_bench -- interference <file>.purrasm           # every occurrence
cargo run --release -p pm-testing --bin assembly_bench -- interference <file>.purrasm contacts  # and what only touches
cargo run --release -p pm-testing --bin assembly_bench -- move <file>.purrasm "<label>" 3       # 3 degrees a step
```

The comparison run of the special cases also does not run in the gate but as a command of its own after changes to the intersection computation or to the sewing in of blends. A special case is an optimization and must give the same as the general case. With the Cargo feature `verify-special-cases`, wherever the kernel takes such a shortcut, it additionally computes the general path and reports a bug (`Internal.Inconsistent`) if the two contradict each other or the general path fails. So far this checks the exclusion of closely joined pieces of a blend chain (`joined_closely`), in both parts: their intersection is computed anyway and must not have a branch in both pieces, and every crossing of a face intersection of the one piece with the other must belong to an end of this intersection. The model stays that of the special case, and the check does not count towards the counters of the feature; a counter can come out lower where the check filled a cache. Expected is: no test fails, no hash changes. The run takes about 46 s instead of 28.5 s for the features of the part tests; 16 s of that go to `fillet/round-over-a-hole-near-its-axis-keeping-its-rim`, the known limit of the general path (described at the exclusion in `stitch.rs`). The tests of `pm-operations` do the same check on every run.

```sh
cargo run --release -p pm-testing --features verify-special-cases   # all part tests with the check of the special cases
```

The robustness run of the intersection of two faces (`robust`, group R of the SSI plan) does not run in the gate but as a command of its own, e.g. nightly: from a seed it draws random pairs from seven families (plane, cylinder, cone, sphere, torus, bicubic NURBS with random control points, blend band) in a random rigid position, writes each in the format of the SSI tests and checks what holds for every pair: no bug, no failure, where an undecided region belongs (R1, with the share of pairs with a region per reason and per family), symmetry, mirroring and divisibility as in every SSI test (S13, the mirroring, S14), the sign of the distance on a grid of 512 × 512 against the result in both directions (R2), 8 rigid motions (R3), perturbations of the points by ±1 ulp and ±τ/2 (R4, only reported), the corner of the model space (R5) and the time per pair against three times the target of its class (R6). Pair `k` depends only on the seed and on `k`: `--pair k` computes it alone, `--pair k --toml` writes its file, which runs unchanged as an SSI test under `kernel/parts/ssi/`. The run ends with status 1 if a pair has a finding; the times depend on the load. 10,000 pairs take about half an hour on 6 threads.

```sh
cargo run --release -p pm-testing -- robust                          # 10,000 pairs, seed 1, one thread per processor
cargo run --release -p pm-testing -- robust --seed 7 --pairs 500 --threads 6
cargo run --release -p pm-testing -- robust --json > r.json          # every pair as JSON
cargo run --release -p pm-testing -- robust --report r.json          # the text of a stored run
cargo run --release -p pm-testing -- robust --pair 257 --toml > ssi/p257.ssi.toml   # a finding as an SSI test
cargo run --release -p pm-testing -- robust --pair 3883 --toml --motion 0 > ssi/p3883m0.ssi.toml   # a finding of R3
```

The round trip through STEP (`step`) also does not run in the gate but before a push or after a change to the writer, the reader or the import: it builds every part test that builds, writes its solids as a STEP file, reads them back with the kernel's reader and compares body by body counts (shells, faces, edges, vertices and one vertex more per ring edge), volume, area and center of mass with the tolerances that the uncertainty of the file and the measurement leave, and face by face loops, lanes and area. It ends with status 1 as long as a body does not come back, and names each with its deviations and the kinds of its surfaces; over all part tests it takes about 12 minutes in the release build. In the gate it runs on five part tests (`crates/testing/tests/step.rs`), over all of them as an ignored test.

```sh
cargo run --release -p pm-testing -- step                         # all part tests
cargo run --release -p pm-testing -- step --out <directory> loft  # the tests under loft/, keeping the files
cargo test --release -p pm-testing --test step -- --ignored        # the same run as a test
```

The round trip through Unknit and Knit (`unknit`) runs the same way after a change to one of the two: every body of every part test that builds is taken apart into a sheet per face, knit again and compared: the names of its faces, its counts, volume and area, and the full check of the kernel. Sheets of one face and bodies of several shells are left out and counted. In the gate it runs on six part tests (`crates/testing/tests/unknit.rs`).

```sh
cargo run --release -p pm-testing -- unknit                       # all part tests
cargo run --release -p pm-testing -- unknit loft                  # the tests under loft/
```

The tests compare nothing digit by digit. Counts, names and the outcome of a test are exact; everything measured has a tolerance, against the expectations as against the snapshot:

| Quantity | Tolerance |
|---|---|
| Volume | 1% |
| Area | 1% |
| Center of mass, corners of the box | 1% of the diagonal of the box |
| Counters of a feature | ±60% of the snapshot, at least 20 counts |
| Swings of the curvature along the lines of the parameters | at most the number expected on each of 50 lines each way; a swing counts from 1% of the range of the curvature along its line |
| two runs of the same part (trace off, on, full) | every vertex within the distance of two equal shapes (twice the largest local tolerance) |
| result of an SSI test | every point and every sample point within the same distance |

A Face that ripples has the volume and the area of one that does not. Where fairness is what a test is about, `curvature_swings` of a body says how often the mean curvature of its Faces may go to and fro along any line of their parameters: `along_u = 1` allows one swing on each of 50 lines on which u runs. A few chosen lines do not hold a Face: a ripple beside a side lies between them. One hump is one swing, a curvature that only rises has none, and each ripple on the way adds one ([fairness.rs](../kernel/crates/testing/src/fairness.rs)).

Three things hold for every part, whatever its test expects, and the run checks them behind every feature: every Body is valid, the trace changes nothing, and no feature turns around an Edge it keeps ([names.md](names.md#the-direction-of-an-edge); the check is [directions.rs](../kernel/crates/testing/src/directions.rs)). The check asks the geometry where the naming asks the topology: an Edge that keeps its name and lies on a Face that keeps its own is turned where its Lane on that Face runs the other way and its Curve does so too. A rim, whose name is that of its one Face, is compared only where it still passes through its place: a trim leaves another rim under the same name.

What lies within the tolerance is unchanged and needs no approval. A counter outside its tolerance, upward as well as downward, makes the test fail. If the different work is intended (e.g. a cheap step more often instead of an expensive one), `approve` with the names of the tests approves it; every other failure stays one.

A new part test is created in the tab `Debug` with "Save as test" or with `cargo run -p pm-testing -- new <feature>/<name> --description "…" < part.part.json`. Both write the part and a `<name>.test.toml` with the expectations suggested from the result (`[fails]` with `feature` and `error` for a part that must fail; `[[warns]]` with `feature` and `warning` for a warning a feature must say, never suggested but written by hand; `[[bodies]]` with `name`, counts, `volume`, `area`, `centroid`). Check the values by hand, preferably against computed ones, then approve. A part from a hand-written FeatureScript program (in the form of the library) is produced by `cargo run -p pm-testing -- translate < program.fs > part.part.json`. A part with a Subd feature holding one of the cages of the tests of `kernel/parts/subd/` is produced by `cargo run -p pm-testing -- subd <case> > part.part.json` (the cases are the names of the tests; the cages are built in `crates/testing/src/subd_parts.rs`, and `crates/testing/tests/subd.rs` checks that the files of the directory are what the command writes, that their numbers are those of a fine mesh of the complex, and what holds of every Subd body). The dev server does not reload changed files under `apps/web/server`; restart it after a change there.

A bug report becomes a regression test as soon as the bug is fixed: `cargo run -p pm-testing -- new bugs/<name> --description "…" < ../bug-reports/<timestamp>/attempted.part.json` (or `part.part.json` if nothing was attempted), check the suggested expectations, approve. `new` rejects a part that still aborts with a bug: a bug is never the expected result.

The library builds the parts of the dataset CADFS and compares them with the STEP files that Onshape built from the same programs. Download once (the three files from `kernel/library/manifest.toml`, 8.2 GB; needs `hf`), then in the directory `kernel/`:

```sh
cargo run --release -p pm-testing -- library fetch --data <data>           # download and check checksums
cargo run --release -p pm-testing -- library verify --data <data>          # only the checksums
cargo run --release -p pm-testing -- library run --data <data>             # 5000 parts evenly distributed, about 20 s
cargo run --release -p pm-testing -- library run --data <data> --limit 500 # fewer parts
cargo run --release -p pm-testing -- library run --data <data> --unlimited # all 382,609 parts, well over an hour
cargo run --release -p pm-testing -- library run --data <data> <id>…       # individual parts
cargo run --release -p pm-testing -- library audit --data <data> --out <directory> --ids <file>  # check the shape against the reference, writes audit.json
```

The run writes the results per chunk to `kernel/library/results/` and the report to `kernel/library/report.md`; both are committed with the code. It reads the fonts of the texts (`skText`) from the directory `fonts` next to `<data>` or from `--fonts <directory>`; which fonts these are and where they come from is in [doc/sketch-text.md](sketch-text.md).

The prepared programs can differ from the original models: for example, mirrored circles lack the original running direction, although their queries keep the old sense. For the comparison with the original models there is therefore a separate manifest. It adds the sketch metadata, restores circle directions for queries and uses the original STEP references. Missing or ambiguous directions are rejected as `Unsupported` when used. The geometry of primitive sketch elements serves for the assignment; generated names and suffixes do not determine a direction.

```sh
cargo run --release -p pm-testing -- library fetch --data <data> --manifest library/original/manifest.toml
cargo run --release -p pm-testing -- library verify --data <data> --manifest library/original/manifest.toml
cargo run --release -p pm-testing -- library run --data <data> --manifest library/original/manifest.toml --limit 10000
```

This run writes next to its manifest into `kernel/library/original/`, independently of the existing comparison of prepared programs. Both use the same fixed dataset revision and the same ID selection. The original comparison needs four files (about 13.4 GB, partly shared with the prepared comparison). Its metrics are not directly comparable with those of the prepared comparison because of the different input data and references. `--out <directory>` overrides the output target for both. A single program with original sketch data can be exported with `cargo run --release -p pm-testing -- translate --sketches sketch-info.json < program.fs > part.purr`.

`target/release/reference_metrics <part.step>` measures a STEP file and prints the number of bodies and faces as well as volume in mm³ and surface area in mm² as JSON.

`cargo test -p pm-protocol` writes the TypeScript types of the protocol to `app/packages/protocol/src/generated` along the way; `npm run generate` in `app/` regenerates them together with the index.

UI, in the directory `app/`:

```sh
npm run check      # TypeScript, oxlint, Prettier, Vitest
npm run e2e        # end-to-end tests in Chromium, against the native kernel behind the debug server
npm run e2e:wasm   # the same tests against the kernel as WebAssembly in a web worker (builds the module first)
```

The tests run against the app as built for them (`npm run dev:native -- --built`: optimized as for production, with the app on the window for the tests to read), which Vite's preview server serves. The gate runs `npm run e2e`: the tests take as long on either kernel, and the debug server is there when the kernel's tests are built (alone, `npm run e2e` builds it, in the profile `dev`), where the WebAssembly module takes minutes. The end-to-end tests run side by side, one page per two threads of the processors and at most six (each page takes up to about 0.65 GiB, and everything runs under a limit of 6 GiB), each page with its own kernel: a session of the debug server, which handles the requests of different sessions side by side and those of one session one after the other, or an instance of the WebAssembly module.

A run tests the code of the worktree it runs in: it always starts its servers itself, on two ports that belong to the worktree (from its path, 20000 to 29999), so that runs in two worktrees do not meet. Starting takes a few seconds once the kernel is built. If a run that was killed left a server behind, the next one ends at once and names the port.

For the end-to-end tests Playwright needs its browser once: `npx playwright install chromium`.

Desktop app, in the directory `desktop/` (it builds the kernel into its own build directory, in its own profiles):

```sh
cargo fmt --check
cargo clippy --all-targets -- -D warnings
cargo test
shellcheck ../tools/package.sh icons/generate.sh
```

## Docs

The documentation of the kernel is generated from the code: `npm run docs` in `app/` builds it into `kernel/target/walkthroughs`, the command `Docs` in the tab `Debug` opens it (see [Docs](features.md)). How it is written is in [doc/writing-docs.md](writing-docs.md). How the icons of the UI are drawn and how a new one is created is in [doc/ui/icons.md](ui/icons.md). How part files of the earlier application are opened, and the designs of the features this needs, is in [doc/fwpart-compatibility.md](fwpart-compatibility.md).
