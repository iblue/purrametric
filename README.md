<div align="center">

<img src="desktop/icons/128x128@2x.png" alt="The Purrametric cat" width="128">

# Purrametric

**Parametric CAD with its own geometry kernel, in the browser and on the desktop.**

[Website](https://purrametric.de) · [Features](doc/features.md) · [Quick start](#quick-start) · [Development](doc/development.md) · [License](#license)

</div>

![A hair dryer modeled in Purrametric: a lofted barrel with a rounded handle, hollowed to a thin shell, with its feature tree on the left](doc/images/screenshot.png)

Purrametric is a CAD application built from the ground up: a B-rep kernel written in Rust and a user interface in TypeScript and React. You draw sketches, turn them into solids and surfaces, and change any step later; the part rebuilds itself.

The goal is a kernel that can stand beside the commercial ones.

> **Status:** in active development. Much works, some features still fail on difficult geometry, and the file format and the interfaces may change. The [list of features](doc/features.md) says what is built.

## What it can do

- **Sketch** in 2D and 3D with geometric constraints, dimensions, splines and text.
- **Model solids:** extrude, revolve, sweep, loft, fillet, chamfer, hole, rib, shell, draft, Boolean, patterns and mirror.
- **Model surfaces:** trim, trim with each other, extend, knit, offset and thicken, make solids of what they enclose, and fill a boundary with a smooth NURBS surface.
- **Shape surfaces at their control points:** drag the net of any face, soften it or lower its degree, align it with another sheet up to G3, and judge it with zebra stripes, contours and the deviation.
- **Sculpt free-form shapes** with SubD modeling, as part of the same history.
- **[Optimize topology](doc/optimization.md)** for stiffness under loads and fixtures, edit the result as SubD and inspect stress and displacement.
- **Edit directly:** move or delete faces, also on imported bodies.
- **Assemble** parts with mates, patterns, exploded views and interference detection.
- **Inspect** with measuring, section views, mass properties, zebra stripes, contour lines, the sides of the Faces, curvature and continuity.
- **Exchange** files: STEP import and export, STL export.

Each one is described in [doc/features.md](doc/features.md), with links to its rules and limits.

## What makes it different

- **A kernel of its own.** No existing CAD kernel underneath; the geometry, the topology and the operations are written here.
- **The same result everywhere.** The kernel computes deterministically, natively as well as in WebAssembly.
- **References that hold.** Faces, edges and vertices have stable names, so that later features still find them after a change.
- **Tolerances taken seriously.** Comparisons of measured numbers have three outcomes, not two, and a lint enforces it.
- **A kernel you can look into.** A debugger in the app steps through the Rust code and draws its variables in the 3D view.

## Quick start

You need [Rust](https://rustup.rs) (via rustup, which installs the right version) and Node 26.12.1 or later with npm.

```sh
cd app
npm ci
npm run dev
```

This builds the kernel as WebAssembly and starts the app, usually at http://localhost:5173.

The native kernel, the debugger and the desktop app for Linux, Windows, macOS and FreeBSD are described in [doc/development.md](doc/development.md).

## Project structure

| Directory | Content |
| --- | --- |
| [`kernel/`](kernel) | the CAD kernel: a Rust workspace, one crate per layer, and its test parts |
| [`app/`](app) | the user interface: TypeScript, React and a WebGL 2 viewer |
| [`desktop/`](desktop) | the desktop app (Tauri 2), with the kernel running natively in its process |
| [`doc/`](doc) | the rules, cases and designs behind the features |
| [`tools/`](tools) | scripts for tests, packages and the generated documentation |

## Checking and documentation

```sh
tools/gate.sh               # every check a change passes before it goes to main
tools/land.sh               # lands committed changes on main, together with those of other worktrees
cd app && npm run check     # types, lint, formatting and unit tests of the UI
cd app && npm run docs      # builds the documentation of the kernel from its code
```

What these need, the remaining checks and the tools for measuring are in [doc/development.md](doc/development.md#checking). How the code is documented is in [doc/writing-docs.md](doc/writing-docs.md).

## Contributing

The rules for code, architecture, tests and language are in [AGENTS.md](AGENTS.md); please read them before you change something. In short: every function states its contract, every number is a named and explained constant, and a fix follows from a general rule, not from a special case.

## License

Purrametric is under the [MIT License](LICENSE).

Fonts and test data of third parties keep their own licenses, see [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
