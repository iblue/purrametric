# STL export

Status: built. The deviations of the code from the signed-off draft are corrected in the text and listed under [Corrections while building](#corrections-while-building); what the sweep over the part tests found is under [Open points](#open-points).

This document specifies the export of solids as an STL file, a mesh of triangles, in the new architecture: its rule and its cases, the options, where it lives in the layers, what it needs from the tessellation, its contracts, costs, UI and tests. The STEP export beside it is described in the module of its writer (`kernel/crates/exchange/src/step_write.rs`) and in the [README](../README.md); the tessellation it builds on in the module of `kernel/crates/analysis/src/tessellate.rs` and in [tessellation-seam.md](tessellation-seam.md). What the earlier application did is at the end ([The earlier application](#the-earlier-application)).

## Goal

The user writes the solids of the part as an STL file, for 3D printing, slicers and programs that take meshes, as the earlier application offered. The file

- deviates from the exact solids by at most the deviation the user chooses: in mm, or as a fraction of the size of what the file holds;
- is closed: every side of every triangle meets exactly one other triangle of its Body, at the same two points of the file (the same numbers), running the other way, so that a slicer finds no hole, no T-junction and no side shared by three triangles;
- is oriented: the corners of every triangle run counterclockwise seen from outside the material and its normal points out of the material, on the Faces of a cavity as well;
- is the same file, byte for byte, for the same part and the same options, on every machine, with any number of threads, native and in WebAssembly, whether the part was opened or reached by edits;
- is in millimetres.

Compatibility: a user of the earlier application who exported the part gets, with the defaults, a binary STL of the solids of the part, named after the part, with the accuracy the earlier application used (1/2500 of the size, 0.3 rad between normals); the new file is closed by check.

## Principle

**The file is the kernel's tessellation of the solids at one quality, every point of the mesh the one point of the Body it samples: a Vertex, a sample of an Edge, or a point of a Face. Which points of the mesh are one is decided by the topology, never by a distance. Each point lies on the object of lowest dimension it samples (the point of the Vertex, else the point of the Curve of the Edge at the sample, else the point of the Surface of the Face) and is written once in the numbers of the file; a triangle whose three corners are not three different points of the file is left out. The chord of the tessellation is the deviation asked for less the largest tolerance of the Bodies and the rounding of the numbers of the file, so that the file deviates from the solids by at most the deviation asked for.**

Why the mesh is closed: in a solid every Edge has exactly two Lanes. The meshes of the two Faces sample it at the same parameters, the samples the Faces of an Edge share (decided once for all Faces at it, `Boundaries`), and the refinement never splits a side on a Lane (`Side::Fixed`), so every side on a Lane runs between two consecutive samples and the other Face has the same side running the other way: no T-junction. Inside a Face the mesh is one triangulation of the region of the Face in the parameter plane, in which the plane holds some points of the Face more than once: the two copies of a point on the line where the mesh of a periodic Surface closes (the seam of [tessellation-seam.md](tessellation-seam.md), whose copies the refinement splits together), the opposite sides and the four corners of the rectangle of a Face around a torus, and the points along a pole. Taking them as one point closes the mesh across the seam and collapses the triangles with two corners on one pole. Such a triangle bounds nothing; leaving it out pairs its two remaining sides, which now run between the same two points in opposite directions, with each other's neighbours. The same holds after the points are rounded to the numbers of the file: two points with the same numbers are one point of the file, and a triangle that then has two corners at one point is left out. Where that leaves a side unpaired (points of different objects of the Body rounding to the same numbers), the file would be open, and the writer refuses it rather than write it.

Why it deviates by at most d: the refinement keeps every triangle within the chord c of the Surface of its Face (measured at its corners, the middles of its sides and its centre). Moving a corner from the Surface of its Face to the Curve of its Edge or to its Vertex moves it by at most the tolerance t of that Edge or Vertex; rounding it to the numbers of the file moves it by at most r. A triangle moves no further than its corners, so it lies within c + t + r = d of the Surface.

### Cases

| Case | Points that are one | Triangles left out | Result |
|---|---|---|---|
| A solid of planes, cylinders and cones (a block with a hole) | the points of every Vertex and every sample of an Edge, across its two Faces | none | closed; plane Faces are not refined |
| A solid with a cavity | as above | none | a second closed piece whose triangles face into the cavity, out of the material; its volume counts negative |
| Several solids in one file | within each Body | none | the Bodies one after the other, in the order asked, each closed; where two solids touch, a reader that joins points by their numbers joins them there, as the part has them touching |
| One file per Body (option) | as above | none | one request, one file and one download per Body |
| A sheet | — | — | not written (`NotSolid`), as for STEP: an STL file is read as the boundary of material, a sheet has none, and an open mesh is an error for every slicer |
| A Face whose strip the mesh closes on a seam (the mantle of a cylinder) | the two copies of every point on the seam | none | closed across the seam |
| A seam that crosses a Loop several times (a groove that runs out of a cylinder across its rim) | every crossing is a sample of its Lane; its two copies are one point | none | closed |
| An Edge with both Lanes in one Face (an Edge along the closure of a periodic Surface) | the points of its two Lanes, by their samples | none | closed |
| A ring (an Edge without Vertices, the rim of a cylinder) | its first and its last sample | none | closed |
| A pole inside a Face (a whole sphere, the tip of a cone without a Vertex) | all points on the pole | the triangles with two corners on the pole | closed, no triangle of zero area at the pole |
| A pole at a Vertex (the apex of a cone, an apple, a lemon) | the points on the pole and the Vertex | as above | closed at the Vertex |
| The rectangle of a Face around a torus | the points of its opposite sides, its four corners | none | closed |
| A degenerate Edge (an Edge of zero length) | — | — | the kernel has none: a Loop passes a pole by a side along it (the rows above) |
| Faces at a tolerant Edge | the samples of the Edge, placed on its Curve | none | the deviation d includes the tolerance |
| A Vertex at which the Body touches itself (two cones meeting at their apex) | the Vertex | none | closed, every side paired; the point is non-manifold in the file as the Vertex is in the Body |
| A small part, the relative deviation below what the file holds | — | — | `TooFine` with the finest deviation |
| A part far from the origin, whose rounding r leaves no chord | — | — | `TooFine` with the finest deviation |
| Points of different objects closer than the spacing of the numbers of the file where they lie (a narrow slot of a large part) | they round to one point of the file | the triangles collapsed by it | closed where the collapse leaves every side paired; `Rounding` with the Face otherwise |
| A Face whose refinement stops at the most points a mesh may have before it meets the quality | — | — | `Incomplete` with the Face: the coarser mesh is not written, because the file would deviate by more than it states; the user asks for a coarser deviation or writes the Body alone |
| More triangles than a file may hold | — | — | `TooLarge` with the limit |
| A Face that cannot be tessellated (its Loops bound no region) | — | — | a bug of the Body, `Internal` with the Face, as in the view |
| A triangle whose three corners lie on a line after rounding | — | none | written, with the normal zero |
| No Body asked for | — | — | `NoSolid` |
| A choice of Bodies | — | — | the Bodies whose check boxes are on in the dialog, in the order of the main view |
| Hidden Bodies | — | — | the application cannot hide a Body yet; the file holds the Bodies the request names, and the dialog offers those the main view shows, so a Body hidden once hiding exists is not offered |

## Definition

### Options

| Option | Values | Default | Unit |
|---|---|---|---|
| Bodies | the solids of the part, each on or off, at least one on | every solid the main view shows, in its order | — |
| Files | one file, or one file per Body | one file | — |
| Accuracy | Coarse, Standard, Fine (relative to the size), Custom (absolute) | Standard | — |
| Deviation | relative: a fraction f > 0 of the diagonal L of the box of the Bodies of the file; absolute: d > 0 | Standard: f = 1/2500 | mm |
| Angle | the largest angle between the normals of neighbouring points of a mesh, as for the view; > 0, below a right angle in the dialog (the range `acute` of its fields) | Standard: 0.3 rad | rad on the wire, degrees in the dialog |
| Format | binary or ASCII | binary | — |

The presets are constants of the dialog:

| Preset | f | Angle | Why |
|---|---|---|---|
| Coarse | 1/1000 | 0.5 rad, about 29° | for a quick look in another program: about 2.5 times the deviation of Standard |
| Standard | 1/2500 | 0.3 rad, about 17° | the accuracy of the earlier application, with which its users exported |
| Fine | 1/10000 | 0.1 rad, about 5.7° | a part of 200 mm at 0.02 mm, about the smallest step of common printers |
| Custom | d as entered, at first 0.01 mm | as entered, at first 0.3 rad | 0.01 mm: below the step of common printers |

The deviation is resolved by the kernel, which alone knows the geometry:

- d = f · L for a relative deviation, L the diagonal of the union of the boxes of the Bodies of the file ([`AnalysisBodyRef::bounding_box`]); d as given for an absolute one. A file that holds several Bodies takes one box for all of them.
- t is the largest tolerance of an Edge or a Vertex of the Bodies of the file, at least the linear resolution.
- r is the most a point moves when its coordinates are rounded to `f32`: √3 · m · ε₃₂ / 2, m the largest magnitude of a coordinate of that box widened by t (the box is that of the Surfaces of the Faces; a point of an Edge or a Vertex may lie t off them) and ε₃₂ the spacing of `f32` numbers at 1 (a number below 2^(k+1) has a spacing of at most 2^(k−23), and rounding to the nearest moves it by half of that; √3 for the three coordinates). Below the smallest normal `f32` the spacing no longer shrinks with the number: m counts as at least that number, so that r is a bound there too.
- c = d − t − r is the chord of the tessellation. The file is written if c is larger than the linear resolution ([`pm_numerics::LINEAR_RESOLUTION`], the shortest length of the model); otherwise the writer refuses with `TooFine` and the finest deviation it can hold, t + r + `LINEAR_RESOLUTION`. The comparison is exact: d is a number asked for, t a stored tolerance and r a bound of the rounding to `f32`, none of them measured, and at equality the file is refused.
- The quality of the tessellation is `MeshQuality::new(c, angle)`.

### Points, triangles and normals

- **Order:** the Bodies in the order asked; the Faces of a Body in the order of their names, which do not depend on IDs (a part reached by edits and the same part opened from its file have the same names but IDs of different families, see `Part::rebuild`); the triangles of a Face in the order of its mesh; the corners of a triangle as its mesh has them, counterclockwise seen from outside the material.
- **Position:** a point of a Vertex at the point of the Vertex; a point of the sample k of an Edge at the point of the Curve of the Edge at the parameter of that sample; every other point at the point of the Surface of its Face at the (u, v) of its first copy, as the mesh of the Face has it.
- **Numbers:** every coordinate rounded to the nearest `f32`; −0 written as +0, so that equal numbers have equal bytes.
- **Triangles:** a triangle is written if its three corners are three different points of the file (three different triples of numbers).
- **Normal:** n = (b − a) × (c − a) of the written corners a, b, c, computed in `f64`. Written is n / |n| if |n| is larger than 4 · rₜ · s ([`pm_numerics::classify`]: `Greater`), rₜ the rounding r at the largest magnitude of a coordinate of the three corners and s the longest side: the most that rounding each corner by rₜ can change the product of two sides no longer than s. Otherwise (`Less` or `Within`) the normal is written as (0, 0, 0): the triangle has no direction of its own, and the direction the numbers give would be the choice of the rounding. Readers commonly compute a zero normal from the corners.

### Binary layout

| Offset | Bytes | Content |
|---|---|---|
| 0 | 80 | the header: `STL_HEADER` in ASCII, the rest zero bytes |
| 80 | 4 | the number n of triangles, `u32` little endian |
| 84 + 50 i | 12 | the normal of triangle i, three `f32` little endian |
| 96 + 50 i | 36 | its three corners, each x, y, z as `f32` little endian |
| 132 + 50 i | 2 | the attribute byte count, `u16`, 0 |

The file has 84 + 50 n bytes. `STL_HEADER` is `binary STL in millimetres, written by purrametric`: the system as the header of a STEP file names it (`ORIGINATING_SYSTEM`, moved from the STEP writer to the root of the crate so that both writers use one constant), the format and the unit. It does not begin with `solid`, which readers take for the ASCII form, and it holds nothing of the part or the user: no name, no time, no path, so that the same part gives the same bytes. The file name carries the name of the part.

### ASCII layout

```text
solid <name>
  facet normal <nx> <ny> <nz>
    outer loop
      vertex <x> <y> <z>
      vertex <x> <y> <z>
      vertex <x> <y> <z>
    endloop
  endfacet
  …
endsolid <name>
```

One block per Body, named with the name the request gives it (the text the user sees for the Body, worded by the UI as for STEP), every character outside printable ASCII (U+0020 to U+007E) replaced by `_`. Every number in the exponent form with the shortest digits that read back to the same `f32` (e.g. `1.25e1`, `-3e-2`, `0e0`), which the formatting of the language gives without an algorithm of our own; lines end with LF and are indented by two spaces per level. A facet takes at most `ASCII_FACET_MAX_BYTES` = 284 bytes: nine numbers of at most 15 characters (a sign, at most nine significant digits with the point, an exponent of at most four characters with its letter and sign, e.g. `-1.23456789e-38`), the keywords, the spaces and the line ends of its seven lines.

## Algorithm

### Where it lives

| Crate | What | New or extended |
|---|---|---|
| `pm-numerics` | `single_precision_rounding(extent)`: r of a point within `extent` of the origin | new |
| `pm-geometric-algorithms` | `TriangleMesh`: points and triangles as indices, with `joined`, `unpaired_sides`, `volume`, `corners`, `pieces` and `euler_characteristic` | new |
| `pm-topology` | `BodyRef::largest_tolerance`: the largest tolerance of an Edge or a Vertex of the Body | new; the STEP writer uses it in place of computing it inline |
| `pm-geometry` | `Surface::pole_at`: the pole a place of the Surface lies on, by its index among the poles, so that the points of one pole are one point and those of two poles (a sphere) are not | new, beside `Surface::pole_axis`, which now calls it |
| `pm-analysis` | `MeshEdge::samples` and `FaceMesh::copies`: what the points of a mesh sample; `BodyMesh::new`: the meshes of the Faces of a solid joined into one closed mesh, with `face_of` and `face_at_side` to name the Face of a triangle | extended; new |
| `pm-exchange` | `write_stl`, `read_stl` and their types; `ExchangeBody`, the Body with the name a file gives it: the `StepBody` of the STEP writer renamed, one type for both writers | new; `pm-analysis` becomes a dependency of the crate (`kernel/layers.toml` allows it; today it is only a development dependency) |
| `pm-protocol` | `RequestBody::ExportStl`, `ReplyBody::StlFile`, `U8Buffer`, `EnvelopeWriter::push_u8` | new |
| `pm-api` | `export::stl_file`, `Refusal::ExportStl`, `STL_MAX_BYTES` | new |
| `app` | the command, the dialog, the action of the store, bytes in the envelope and in `saveFile`, the texts | new, extended |

`pm-exchange` depends neither on `pm-trace` nor on `pm-errors` (`kernel/layers.toml`), so the meshing in parallel and the check that raises a bug lie in `pm-analysis`, below it; the file format (the numbers of the file, the layout) lies in `pm-exchange`.

### Steps

1. **The tessellation records what its points sample** (`pm-analysis`, `PlaneRegion::mesh`). Two fields, which change no triangle:
   - `MeshEdge::samples: Vec<u32>`, one per entry of `indices`: the position of the parameter of the point among the samples the Faces of the Edge share ([`Tessellation::samples`]), 0 at t0. `PlaneRegion::mesh` has it already: it builds the points of every Lane with their parameters (`flat`) from the parameters of the Lane, which are those samples.
   - `FaceMesh::copies: Vec<(u32, u32)>`: for every point that is a further copy of a point of the Face, the point and its first copy (the smallest index of the points at that place of the Face): the copies on the two lines of the seam and on the opposite sides of the rectangle around a torus (the twins the refinement keeps and splits together, `Twins`), and the points on one pole of the Surface (`Refinement::poles`, grouped by the pole of [`SurfaceEval::poles`]).

   The view gets the same fields; they cost per Face O(boundary points + points on seams and poles).
2. **`BodyMesh::new(body, quality, budget)`** (`pm-analysis`), the mesh of a solid:
   1. The boundaries of the Faces of the Body at `quality` (`Boundaries::new` on the Faces of the Body, as [`AnalysisFaceRef::mesh`] does for one Face), the Faces in the order of their names.
   2. The Faces meshed in that order in groups of `BODY_MESH_GROUP` Faces, each group in parallel (`map_slots`, joined in order; `PlaneRegion::mesh`, the mesh of the view). A mesh that is not complete ends with `Incomplete` and the Face. Every mesh is joined into the mesh of the Body and dropped:
      - the key of a point on a Lane, from `MeshEdge::samples`: sample 0 is the start Vertex of the Edge and the last sample its end Vertex; on a ring (an Edge without Vertices) both are (Edge, 0), its last sample being its first; every other sample k is (Edge, k);
      - a point and its copies (`FaceMesh::copies`) are one class, which has the key of those of its points that have one; two different keys in one class are a bug (`BugKind::Inconsistent`, the Face): two objects of a valid Body never lie at one point of a Face;
      - a key met first in the Body gets a new point at its position (the point of the Vertex, or the point of the Curve at the sample: one evaluation per sample of an Edge in the Body), from then on the same point (a `BTreeMap` from the key to the point, deterministic); a class without a key gets a new point at the position of its first copy;
      - every triangle takes the points of its corners and is left out if two of them are one point.
   3. After every group: more than `budget` triangles ends with `TooLarge`. The sum of whole groups in a fixed order decides, so the result does not depend on the threads.
   4. At the end: the mesh of a solid has no unpaired side (`TriangleMesh::unpaired_sides`). One is a bug (`BugKind::Inconsistent`, `Module::Analysis`, the Face of its triangle): the tessellation broke its contract that the meshes of a Body meet at its Edges, and the export fails rather than write an open file.

   The result: the `TriangleMesh`, every Face of the Body with its first triangle (to name a Face from a triangle), and the quality.
3. **`write_stl(world, bodies, options)`** (`pm-exchange`):
   1. `NoSolid` without a Body, `NotSolid` for a sheet, as `write_step`.
   2. The deviation resolved: L, m, d, t (`BodyRef::largest_tolerance`, the largest over the Bodies), r (`single_precision_rounding(m)`), c; `TooFine` if c is not larger than the linear resolution.
   3. The most triangles of the file: (`max_bytes` less the bytes of the file that are no triangle) / the most bytes of a triangle in the format (50 binary, `ASCII_FACET_MAX_BYTES` ASCII), at most the largest `u32` (the count of the binary form). The bytes that are no triangle: 84 binary (header and count); in ASCII per Body its first and last line, 17 bytes and twice its name.
   4. Per Body in order: `BodyMesh::new(body, quality, the triangles still free)`.
   5. Rounding: `BodyMesh::joined` with the key of a point the bits of its three coordinates rounded to `f32` (−0 as +0): the points of equal numbers become one, at the rounded position, and the triangles without three different corners drop out. An unpaired side after that is `Rounding` with the Face of its triangle.
   6. Encoding into one buffer allocated once: binary of 84 + 50 n bytes, the count written when all Bodies are joined; ASCII as text; the normals as defined.
   7. The result: the bytes, the number of triangles, d and c.
4. **`read_stl(bytes)`** (`pm-exchange`): the triangles of a binary or an ASCII file (binary if its length is 84 + 50 n for the n of its header, ASCII if it begins with `solid`), per solid of the file (one without a name for the binary form) a `TriangleMesh` whose points are joined by their numbers, as readers join them (`TriangleMesh::joined`), and its normals as written. The tests read every written file back with it; a later import of meshes can build on it.
5. **`export::stl_file(state, bodies, accuracy, format, names)`** (`pm-api`): the names of the request resolved to Bodies of the state the main view shows (the loop of `step_file`, made one function both call), `write_stl` with `STL_MAX_BYTES`, its errors turned into `Refusal::ExportStl` with the name of the Body or the Face.
6. **The session** answers `RequestBody::ExportStl` with `ReplyBody::StlFile`, the bytes pushed into the envelope (`EnvelopeWriter::push_u8`), not into the JSON header.

### What is reused

- The tessellation of the view: `Boundaries::new`, `PlaneRegion::mesh`, `MeshQuality`, `MESH_MAX_POINTS`, `map_slots`. There is no second tessellator; the file at a quality is what the view shows at that quality, joined.
- [`AnalysisBodyRef::bounding_box`], [`EdgeRef::largest_tolerance`], `largest_tolerance` and `larger_tolerance` of `pm-numerics`.
- From the STEP export: the Body with its name (`ExchangeBody`), the resolution of the names of the request, the refusal of sheets, the system named in the header, and in the UI the file name (`fileNameOf`), the naming of an unnamed part (`askName`, `nameAnd`) and the download (`saveFile`).
- In the tests: [`AnalysisBodyRef::mass_properties`], [`AnalysisBodyRef::area`], `OrientedShellRef::genus`, and the runner of the part tests of the STEP round trip (`TestRunner`, `in_parallel`, `MASS_TARGET`).

### What the present kernel lacks for it

- The points of a Lane in the mesh of a Face are points of the Surface of the Face (`face.point(uv)`): two Faces meet at an Edge at the same parameters but only within the tolerance of the Edge, not at the same numbers, and the mesh records neither the parameter of a point on a Lane nor which points are copies on a seam or a pole. A file from the meshes of the view would be open at every Edge for a reader that joins points by their numbers. Step 1 adds what is missing; the positions of step 2 put the points of an Edge on its Curve.
- The meshes of the view keep the triangles along a side on a pole, which have two corners at one point in space and no area; harmless for the view, left out of the file.
- The envelope carries buffers of `f32` and `u32` only, and `UiEnvironment::saveFile` takes only text.
- The STEP writer computes the largest tolerance of its Bodies inline; `BodyRef::largest_tolerance` takes its place.

## Contracts

### `pm_exchange::write_stl`

```rust
pub fn write_stl(world: &World, bodies: &[ExchangeBody<'_>], options: &StlOptions) -> Result<WrittenStl, StlWriteError>
```

- **Parameters:** `world`, the World of the solids; `bodies`, the solids with the names an ASCII file gives them, in the order of the file; `options`: `accuracy` (`StlAccuracy { deviation, angle }`, the deviation `StlDeviation::Relative { fraction }` or `Absolute { deviation }` in mm, the angle in rad), `format` (`Binary` or `Ascii`), `max_bytes` (the most bytes the file may have).
- **Preconditions:** the Bodies are Bodies of `world`, distinct and valid (their full check is empty); the accuracy is one `StlAccuracy::checked` gives: `fraction`, `deviation` and `angle` positive and finite (the API refuses others as a bad request, by the same function); `max_bytes` holds at least one triangle.
- **Postconditions:** the bytes are laid out as defined; every Body is closed and oriented in the file: every side of a triangle of a Body meets exactly one other triangle of the Body at the same two points of the file, running the other way; the mesh and the boundary of the Body lie within d of each other as the refinement measures them (at the corners, the middles of the sides and the centres of the triangles); a triangle smaller than the moves of its corners (t + r) may turn over, within d; the same arguments give the same bytes.
- **Returns:** `WrittenStl { bytes, triangles, deviation, chord }`: the file, the number of its triangles, d and c in mm.
- **Errors:** see the table below.
- **Cost:** see [Costs](#costs).

### `pm_analysis::BodyMesh::new`

- **Parameters:** `body`, a solid; `quality`, the quality of the meshes of its Faces; `budget`, the most triangles the mesh may have.
- **Preconditions:** the Body is a valid solid.
- **Postconditions:** as in step 2; no side unpaired; no triangle with two corners at one point; every point of a Vertex at the point of the Vertex, every point of a sample on the Curve of its Edge; the same Body and quality give the same mesh in every family of IDs.
- **Errors:** `BodyMeshError::Incomplete(FaceId)`, `BodyMeshError::TooLarge`. A Face that cannot be tessellated and an unpaired side raise bugs.
- **`BodyMesh::joined(key)`:** the mesh joined as `TriangleMesh::joined` joins it, every Face with its first triangle among those kept; for the rounding to the numbers of a file. Cost as `TriangleMesh::joined`.
- **Invariant of `BodyMesh`** (established by `new` and `joined`): every index of a triangle is below the number of points and its three corners differ; the Faces are given in the order of their triangles, each with its first triangle.

### `pm_geometric_algorithms::TriangleMesh`

- **Invariant** (established by its constructors): every index of a triangle is below the number of points; the three corners of a triangle differ.
- `joined(key) -> (TriangleMesh, Vec<u32>)`: the points with the same key (`Ord`) as one point at the position of the first of them, in the order of first use; the triangles without three different points left out; and per triangle kept its index in this mesh. A key that tells all points apart gives the mesh itself where the points are numbered in the order of their first use, else the same mesh renumbered. Cost O(points · log points + triangles).
- `unpaired_sides() -> Vec<(u32, u32)>`: the sides (from, to) of triangles for which the mesh does not hold exactly one side (to, from), or holds (from, to) more than once; empty for a closed, consistently oriented mesh. Cost O(triangles · log triangles), the 3 · triangles sides sorted.
- `volume() -> f64`: Σ (a − o) · ((b − o) × (c − o)) / 6 over the triangles, o the centre of the box of the points, which does not change the sum of a closed mesh and keeps its terms small far from the origin: the volume enclosed by a closed mesh, positive when it is oriented outward. Of a mesh with unpaired sides the sum depends on o and encloses nothing (no precondition: the sweep computes it before it judges the sides).
- `corners(t)`: the three points of a triangle; `pieces()`: the meshes of the triangles connected by their sides, each with the points it uses; `euler_characteristic()`: V − E + F of the points the triangles use, their sides (each pair of corners once) and the triangles.

### `pm_numerics::single_precision_rounding`

`single_precision_rounding(extent: f64) -> f64` = √3 · max(extent, m₃₂) · ε₃₂ / 2, m₃₂ the smallest normal `f32`: the most a point within `extent` of the origin (every coordinate of magnitude at most `extent`) moves when its coordinates are rounded to the nearest `f32`; below m₃₂ the spacing of the subnormal numbers is that at m₃₂. Precondition: 0 ≤ `extent` ≤ the largest `f32`. The bound lives in `pm-numerics` with the other precisions.

### `pm_topology::BodyRef::largest_tolerance`

The largest tolerance of an Edge or a Vertex of the Body, at least the linear resolution ([`EdgeRef::largest_tolerance`] over its Edges, and its Vertices). O(Edges + Vertices of the Body).

### Protocol

```rust
/// Write solids of the part in the state the main view shows as an STL file. Changes nothing.
/// The reply is ReplyBody::StlFile.
RequestBody::ExportStl {
    /// The solids, each with the name an ASCII file gives it (as the user sees it), in the order of the file.
    bodies: Vec<NamedBody>,
    /// The largest deviation of the file from the solids, and the largest angle between neighbouring normals.
    accuracy: StlAccuracyView,
    /// Binary or ASCII.
    format: StlFormatView,
}

/// The answer to ExportStl: the file. The UI saves it as it is.
ReplyBody::StlFile {
    /// The bytes of the file.
    content: U8Buffer,
    /// The number of its triangles.
    triangles: u32,
    /// The deviation the file holds, in mm (d, resolved from a fraction).
    deviation: f64,
}
```

`StlAccuracyView` is `{ deviation: { type: "relative", fraction } | { type: "absolute", mm }, angle }` (the tag `type`, as every tagged enum of the protocol has it); the kernel refuses a fraction, a deviation or an angle that is not positive and finite as a bad request. `U8Buffer` is a buffer of bytes in the envelope like `F32Buffer` and `U32Buffer` (tag `u8`, the same alignment); the UI makes a `Uint8Array` view of it.

### Errors

Codes and data as the UI receives them (`Refusal::ExportStl(StlWriteError, Option<Name>)`, code `ExportStl.<variant>`):

| Code | Data | When |
|---|---|---|
| `ExportStl.NoSolid` | — | no Body asked for |
| `ExportStl.NotSolid` | `o0`: the Body | a Body is a sheet |
| `ExportStl.TooFine` | `n0`: the finest deviation, mm | c = d − t − r is not larger than the linear resolution |
| `ExportStl.Incomplete` | `o0`: the Face | its refinement stopped at the most points a mesh may have before every triangle met the quality |
| `ExportStl.TooLarge` | `n0`: the most triangles of the file in the format | the meshes have more triangles |
| `ExportStl.Rounding` | `o0`: the Face | after rounding to the numbers of the file a side of a triangle of the Face is unpaired |
| a bad request (`RequestError::BadRequest`, no text for the user: a bug of the UI) | the detail | a name the session never gave or that is no Body of the state; a fraction, deviation or angle not positive and finite |
| `Internal.*` | the Face | a Face that cannot be tessellated, or a joined mesh with an unpaired side: bugs |

## Costs

T triangles, P ≈ T / 2 points of the file, B boundary points (points on Lanes) of a Body.

| Step | Time | Memory |
|---|---|---|
| Boundaries of a Body | as for the view: per Face a triangulation of its boundary (repeated for every halving of its chord) and a second where shared samples differ; per Edge its samples | O(B) for all Faces of the Body at once |
| Meshes of the Faces | per Face O(p · log p) and a few evaluations of the Surface per point, plus the side normals the file does not use (about 1.5 normals per triangle); in parallel per group | one group of meshes, about 120 bytes per triangle (points, normals, (u, v) and indices, side normals), at most `BODY_MESH_GROUP` Faces at `MESH_MAX_POINTS` each |
| Joining | O(p) per Face, O(B · log B) for the keys; one evaluation of a Curve per sample of an Edge | the mesh of the Body: 12 bytes per triangle and 24 per point, about 36 bytes per triangle; a key per boundary point |
| Check of a Body | O(T · log T) | 24 bytes per triangle while it runs |
| Rounding and its check | O(P · log P + T · log T) | the joined copy of the mesh of the Body (about 36 bytes per triangle) and the map of numbers (16 bytes per point) while it is made, 24 bytes per triangle while the check runs |
| Encoding | O(T), one square root per triangle, no allocation per triangle | the file: 50 bytes per triangle binary, about 250 ASCII |
| Transport | one copy into the envelope, one into the download | as the file, each |

The peak in the kernel is therefore about 200 bytes per triangle for a binary file (the mesh of the Body and its joined copy, the map of numbers, the check, the file, the envelope) plus one group of meshes: a file of 10⁶ triangles about 200 MB. Time and memory of the tessellation are those of the view at the same chord; a coarser deviation than the view's costs less. The view's meshes are not reused, since the chord of the view follows the zoom. Measured numbers come with the sweep over the part tests (`stl --perf`), not before.

Constants:

- `BODY_MESH_GROUP` = 64 (`pm-analysis`): the Faces meshed together before their meshes are joined and dropped. Enough Faces to keep the threads of a large machine busy (a few per thread at 16 to 32 threads); few enough that a group of Faces at the most points a mesh may have (about 10 MB each, `MESH_MAX_POINTS`) stays below 1 GB. Depends on nothing else.
- `STL_MAX_BYTES` = 2²⁸ = 256 MiB (`pm-api`): the most bytes of a file. The kernel in WebAssembly has 4 GB of addresses; a file of this size holds about 5.4 · 10⁶ triangles binary (about 0.95 · 10⁶ ASCII), whose meshes, check, file and envelope take about 1.1 GB, and the envelope and the download about another 0.5 GB in the page. A file a slicer is given rarely has more than a few million triangles. Depends on the memory of the WebAssembly kernel.
- `ASCII_FACET_MAX_BYTES` = 284 (`pm-exchange`): see the ASCII layout.

A long export can be cancelled as every request is (the kernel restarts).

## UI

- **Command** `exportStl` in the registry beside `exportStep`: icon `exportStl` (the file with the arrow of `exportStep`, a triangle of a mesh as its accent; specified in [ui/icons.md](ui/icons.md)), label `command.exportStl`, tip `tip.exportStl`, enabled in the model when the main view shows a solid (`hasSolid`, as `exportStep`), in the title bar after `exportStep`. Run: an unnamed part is named first (`askName` with the purpose `exportStl`, `naming.titleExportStl`); then the dialog opens.
- **Dialog** (a `PartDialog` of the kind `exportStl`):
  - Bodies: a check box per solid of the main view, named as the user sees it (`nameLabel`), all on; Export is disabled with none on.
  - Files: "One file" or "One file per Body"; the second only with two or more Bodies on.
  - Accuracy: Coarse, Standard, Fine, Custom; Custom shows the deviation (a length input in the units of the app, sent in mm) and the angle (in degrees, sent in rad, below 90°: the range `acute` of the fields of the app).
  - Format: Binary or ASCII.
  - Export (primary) and Cancel.
  - The choices are remembered as preferences of the user (as the light of the view), not in the part.
- **Export:** one request per file (`exportStlFiles`), one after the other: each file is offered and told before the next is asked for. A file is named `stlFileName(part)` (`fileNameOf` with `.stl`), or per Body `stl.bodyFileName` with the part and the Body, made safe the same way. On the reply the UI offers the bytes for download (`saveFile`, which now takes text or bytes) and shows `notice.stlWritten` with the file, the triangles and the deviation (in the units of the app). On a refusal the store shows the text of the error, as for STEP. The request appears in the log of requests as `log.request.exportStl`.
- **Store:** `actions.exportStl(request): Promise<StlWritten | null>`, `StlWritten` holding the bytes (a `Uint8Array` view on the envelope), the triangles and the deviation; the envelope revives a `U8Buffer` as a `Uint8Array`.
- **Texts** (English and German, every key in both dictionaries): `command.exportStl`, `tip.exportStl`, `naming.titleExportStl`, `log.request.exportStl`, `stl.title`, `stl.bodies`, `stl.files`, `stl.filesOne`, `stl.filesPerBody`, `stl.accuracy`, `stl.coarse`, `stl.standard`, `stl.fine`, `stl.custom`, `stl.deviation`, `stl.angle`, `stl.format`, `stl.binary`, `stl.ascii`, `stl.bodyFileName` (`{part} - {body}`), `notice.stlWritten` (`“{file}” written: {triangles} triangles, at most {deviation} from the model.`), `error.ExportStl.NoSolid`, `error.ExportStl.NotSolid`, `error.ExportStl.TooFine` (with `{n0}`), `error.ExportStl.Incomplete`, `error.ExportStl.TooLarge` (with `{n0}`), `error.ExportStl.Rounding`. The units come from `unit.mm` and `unit.deg`.

## Tests

### Unit tests

- **`single_precision_rounding`:** points of random coordinates within an extent move by at most the bound when rounded, also below the smallest normal `f32`; at 1 it is √3 · 2⁻²⁴; at and below the smallest normal `f32` (0 included) it is √3 · 2⁻¹⁵⁰, half the spacing of the subnormal numbers; a negative extent is a bug.
- **`TriangleMesh`:** a tetrahedron has no unpaired side and the volume of its closed form; without one triangle its three sides are unpaired; two tetrahedra sharing a triangle report the sides used by three triangles; a turned triangle reports its sides; turned over, the volume changes sign. `joined` with a key that joins nothing gives the mesh itself (the special case against the general one); an octahedron with every point doubled, joined by position, is closed; a triangle whose corners join drops out, and the indices of the kept triangles are returned.
- **`BodyRef::largest_tolerance`:** the linear resolution on a block; the tolerance of a tolerant Edge or Vertex where there is one; the value the STEP writer computed before.
- **`MeshEdge::samples` and `FaceMesh::copies`:** on a block with a hole, the band of a cylinder, a groove that runs out across the seam of a cylinder, a whole sphere, a torus, an apple and a lemon: the parameters at `samples` are the shared samples in the direction of travel of the Lane, every sample of the Edge at least once; every copy lies at the place of its first copy within the rounding of the Surface and at another (u, v); a plane has no copies, a band one per point on the seam, a whole sphere the points of each of its poles.
- **`BodyMesh::new`** on the Bodies above, a cone with its apex a Vertex, a solid with a cavity, a blend and a SubD Body (the Bodies `pm-analysis` can build in its own tests there: a block, a cylinder, a sphere, a torus, a block with a cavity; the cone, the apple, the blend and the SubD Body through `write_stl` in the tests of `pm-exchange` and in the part tests of the sweep, which build them with the operations above `pm-analysis`; the comparison after `Part::rebuild` in the sweep, which alone has a `Part`): no unpaired side; no triangle with two corners at one point; for each piece (connected triangles) V − E + F = 2 − 2 G of its Shell (`OrientedShellRef::genus`); the volume (`TriangleMesh::volume`) within (c + t) · A of `mass_properties` (A the area of the Body; the bound as in the part tests below, without the rounding, which the mesh of the Body does not have), negative for the piece of the cavity; on a convex Body (sphere, cylinder) not above the exact volume by more than t · A, since chords lie inside; every point of a Vertex is the point of the Vertex and every point of a sample the point of the Curve, bit for bit; `Incomplete` for a Face at a quality it cannot meet within `MESH_MAX_POINTS`; `TooLarge` with a budget below the triangles of the Body; the same mesh in a pool of one thread and of several, and after `Part::rebuild` into a new family of IDs.
- **`write_stl`, binary:** 84 + 50 n bytes; the header `STL_HEADER` followed by zero bytes, not beginning with `solid`; the count; attribute 0; every normal of length 1 or 0, and those of length 1 on the side of the winding; read back with `read_stl`, the triangles and numbers written; byte-identical when written again and after `Part::rebuild`; a Vertex at a coordinate −0 written with the bytes of +0.
- **`write_stl`, ASCII:** the grammar of the layout; one block per Body with its name, non-ASCII characters replaced; every number reads back to the same `f32`; read back, the same triangles as the binary file of the same options.
- **Deviation:** a relative deviation gives the bytes of the absolute one with d = f · L (the special case against the general one); `TooFine` at d = t + r + the linear resolution and a file just above it; a block 4 · 10⁵ mm from the origin with d below its r refused, the same block at the origin written.
- **Rounding:** a long block far from the origin with a slot narrower than the spacing of `f32` numbers there: either written, and closed when read back, or refused with `Rounding` and the Face of the slot.
- **Errors:** `NoSolid`, `NotSolid` with the sheet.
- **Envelope:** `push_u8` round trip, alignment of the buffers after it (Rust and TypeScript).
- **API:** an `ExportStl` request answered with the bytes of `write_stl`; every refusal with its code and data in the table of codes (`errors.rs`); bad requests for a fraction, a deviation or an angle that is 0, negative or not finite, and for a name that is no Body.
- **UI (Vitest):** the command enabled only with a solid; the defaults of the dialog; "One file per Body" sends one request per Body with the names of `stl.bodyFileName`; Custom sends an absolute deviation in mm and the angle in rad; `saveFile` receives the bytes; a refusal shows its text; every new key in both dictionaries.

### Part tests

A sweep over the part tests like the STEP round trip: `cargo run --release -p pm-testing -- stl` (the command shares its options and its loop with `step`) and `crates/testing/tests/stl.rs`, built in the module `stl_export` of `pm-testing`. Every solid of every part test that builds is written at Standard, binary, read back with `read_stl` and judged as a reader sees it, by the numbers of the file:

- **Closed and oriented:** no unpaired side (`TriangleMesh::unpaired_sides`).
- **Topology:** every piece has V − E + F = 2 − 2 G of its Shell.
- **Volume:** the signed volume of the mesh of each Body within d · A of the volume of `mass_properties`, A the exact area of the Body (`area`), plus the accuracy `MASS_TARGET` of both measurements relative to the box of the Body (MASS_TARGET · L³ for the volume, d · MASS_TARGET · L² for the area). The bound follows from the deviation: on every Face the mesh lies within d of the Surface, so the region between them is a layer no thicker than d over the Face, of volume at most d · A_f to first order in d times the curvature, which the presets keep small. The usual error is far below it (plane Faces contribute only by the moves of their corners, and chords deviate by two thirds of their sagitta on average).
- **Normals:** every written normal that is not zero has length 1 within the rounding to `f32` at 1 and lies on the side of the winding of its triangle.
- **Determinism:** a second export is byte-identical, also after `Part::rebuild` into a new family of IDs.

In the gate it runs on a few part tests (a plate with a hole, a loft, the apple from an arc ending on its axis, a groove that runs out across a seam, a SubD Body, a blend, two circles raised on a doubly curved Face); over all part tests as an ignored test, before a push or after a change to the tessellation or the writer. A Body that fails is a finding about the tessellation or the writer, listed with the kinds of its Surfaces.

## Not part of this design

- **3MF.** A ZIP package with an XML model: indexed points and triangles (the mesh of the Body as it is; the joining by the numbers of the file is not needed, since 3MF writes decimal numbers of any precision), the unit, several objects with names, colours and materials (the looks of the part). It needs a ZIP writer (stored entries need only the headers and a CRC-32; compressed ones deflate) without a new external dependency. It is the next format after STL, on `BodyMesh`, with a specification of its own.
- **One archive for the files of "One file per Body".** It comes with the ZIP writer of 3MF. Until then there is one download per Body, and a browser may ask before it lets a page download several files.
- **Sheets as open meshes,** closed where the sheet is closed. If a user needs it, it is an option that writes sheets open.
- **A preview of the mesh in the view before the export.** The view already shows the same tessellation at the quality of the view.
- **An Export menu in the title bar.** The earlier application had one menu with STEP and STL; the title bar of the new one has no menus yet, so the command is a second button.
- **Meshes without the side normals.** The meshes of the export compute the normals at the middles of the sides for the renderer (about 1.5 evaluations per triangle), which the file does not use. A mesh without them is an optimization that gives the same triangles; it is built when the sweep over the part tests measures their share.

## Open points

What the draft asked is decided in the text: ASCII is built with binary, since it shares everything but the encoding ("ASCII layout"); the binary header names no part, so that the same part gives the same bytes ("Binary layout"); a sheet and a Face that does not meet the quality are refused ("Cases"); the unit is the millimetre, which STL cannot state and slicers assume ("Goal"); the dialog starts with every solid on and does not consult the selection, so that it always starts the same ("UI"); the presets and `STL_MAX_BYTES` have the values of their tables, Standard being the accuracy of the earlier application ("Options", "Costs").

The sweep over all part tests found two kinds of solid that the principle does not cover. Both are refused as bugs (`Internal`), as the principle demands of a mesh that is not closed; neither is built around, since each needs a decision first:

1. **A lens thinner than the chord.** Two Faces that meet along two Edges ending at one Vertex (an intersection curve that ends where the Faces touch) enclose a lens that tapers to the Vertex. Where it is thinner than the chord, both Faces mesh three of their common points on Lanes at the Vertex (the Vertex and a sample of each Edge, or the Vertex and the first two samples of one Edge) as one triangle, in opposite orientations: a fin of zero volume. The side of the fin that is no Lane is then a side of two triangles of each Face, used twice in each direction, so the mesh is a closed, oriented cycle but no 2-manifold there, and `unpaired_sides` reports it. The argument of "Why the mesh is closed" assumed that a side inside a Face is a side of no other Face; it fails where three points on Lanes of a Face are also points on Lanes of the other Face. Found in `bugs/report-222211-square-cut-through-a-loft-under-a-dome` (a Loft and two Planes; the fin at a Vertex of the Loft and the cut Plane) and `meownurbs/earlier-cut-circle-as-wide-as-the-part-175922` (two Cylinders and a NURBS Surface; two fins between a Cylinder and the NURBS Surface). The full check of both Bodies is empty. The candidates, each a change of the principle: (a) "closed" means every side is used as often in one direction as in the other (a cycle), and the file keeps the fin, non-manifold at its side as row "A Vertex at which the Body touches itself" is at its Vertex, within d of the solid; (b) two triangles on the same three points in opposite orientations sum to nothing and are both left out, as a triangle with two corners at one point is: the file is a 2-manifold there, but loses the tip of the lens beyond the chord of the fin, which may lie farther than d from the mesh; (c) the tessellation gives a Face an inner point at such a corner, so that the corners of the two Faces differ: a further rule of the refinement.
2. **Two Loops of a Face that touch at a point that is no Vertex.** In `chamfer/a-grid-of-holes-whose-chamfers-reach-each-other-exactly` the rims of radius 12.5 around neighbouring holes touch at points that are no Vertex of either rim (each rim is a ring with one Vertex). The mesh of the top Plane has one point for a sample of each rim (they lie 5 · 10⁻¹⁵ apart in the parameter plane), so two objects of the Body lie at one point of a Face, which step 2 calls a bug. The full check of the Body is empty: it reports Loops that run along each other (`LoopsCoincide`) and Loops that cross (`LoopsCross`, the rules of Vertex, Edge and Face), not Loops that touch at a point. The principle holds if the Body has a Vertex there, shared by both rims (then the point is the Vertex, non-manifold as in the row named above); the decision lies with the topology (a check of Loops that touch off a Vertex, and the operation that makes them), not with the writer.

The [moved end of a hollow shell](../kernel/parts/bugs/report-132750-move-the-end-of-a-hollow-shell.test.toml) also exhibits the first problem. At a chord tolerance of 0.16009 mm and an angle of 0.3 radians, the Blend and the Loft mesh the same three consecutive boundary samples with opposite winding. Their shared interior diagonal is about 43 nm long and belongs to four triangles. At the preview settings of 0.0625 mm and 0.2 radians the mesh closes. The Standard preset also fails to pair sides on the [six posts](../kernel/parts/bugs/report-130238-drafted-posts-up-to-next.test.toml) and the [single post](../kernel/parts/bugs/report-132914-post-up-to-next-after-move-face.test.toml). With Fine, all three binary files read back as one closed piece each with Euler characteristic 2 and volume within the error bound.

A refinement that preserves both the manifold and the chord bound would have to coordinate the adjacent Faces so that they share sides only between consecutive samples of their common boundary, then recheck the approximation on both Faces.

## Corrections while building

What the code does differently from the signed-off draft, corrected in the text above:

- `single_precision_rounding` is total down to 0: below the smallest normal `f32` the bound is that at it, since the spacing of the subnormal numbers no longer shrinks; the draft's bound √3 · extent · ε₃₂ / 2 was too small there and 0 at extent 0. Its extent is that of the box widened by t, since the box is that of the Surfaces and a point of an Edge or a Vertex may lie t off them.
- The most triangles of a file subtract the bytes that are no triangle (header and count; the first and last line of every solid in ASCII), so that a file at the limit holds them.
- `TriangleMesh` has `corners`, `pieces` and `euler_characteristic` for the checks of the tests and the sweep, and `volume` is defined for every mesh (about the centre of its box, so that its terms stay small far from the origin); `BodyMesh` names the Face of a triangle (`face_of`, `face_at_side`) for the errors; `Surface::pole_at` tells the poles of a Surface apart, so that the points of one pole are one point and those of the two poles of a sphere are not.
- The accuracy is a struct of a deviation (`StlDeviation`) and an angle, checked in one place (`StlAccuracy::checked`) by the writer and the API.
- The protocol tags the deviation with `type`, as every tagged enum of the protocol, not `kind`.
- The dialog takes an angle below a right angle (the range `acute` the fields of the app have), not at most one.
- The Bodies of the tests of `BodyMesh::new` that need operations above `pm-analysis` are tested through `write_stl` in `pm-exchange` and in the sweep; the comparison after `Part::rebuild` is in the sweep, which alone has a `Part`.

## The earlier application

What the earlier application (`src/app/io.js` `stlBinary`, `src/app/app.js` `exportSTL`) did:

- **Command:** "Export STL" in an Export menu, beside "Export STEP"; without a solid a warning and nothing else.
- **What:** the one solid view of the part (`state.body`, all its pieces), not the surfaces (sheets); no options, no ASCII.
- **Mesh:** the mesh of the view: 1/2500 of the diagonal of the Body, at least 1 µm, rounded to the nearest power of two (so that the view kept its meshes across small changes), and 0.3 rad between normals. Its tessellator keyed every point by what it sampled (Vertex, Edge and parameter, cut of the parameter window, pole, interior) and put points of Edges on the Curve and of Vertices on the Vertex, so that Faces met at the same numbers; the file was written from the triangles of the view (corners as `f32` per triangle, no indices) and kept the triangles along a pole, which have no area.
- **File:** binary, header `Purrametric STL <part name>` (cut to 80 characters, every character reduced to 7 bits), the count, per triangle the normal of its `f32` corners (zero for a triangle without area) and attribute 0; named `<part>.stl` after the part, characters other than letters, digits, `-`, umlauts and spaces replaced; type `model/stl`.

What the new export keeps: binary by default, the file named after the part, the accuracy as the default (without the rounding to a power of two, which only the view needed, and with the floor of the file in place of 1 µm), the solids of the part in one file. What changes: closed by check and without triangles of zero area at poles, the deviation is a bound of the file, options, ASCII, the header without the name.

## Links to add

- [README.md](../README.md), section "Status": a bullet "STL export" beside "STEP export" once it is built, linking this document; section "Layout": `exchange` (reading and writing STEP, writing STL).
- [tessellation-seam.md](tessellation-seam.md), first paragraph, where the meshes of the two copies of the seam share their points: a link to this document, where the copies are taken as one point of the file.
- [ui/icons.md](ui/icons.md): the icon `exportStl` in the list of controls, its accent described as that of `exportStep`.
- The description of the package `pm-exchange` (`kernel/crates/exchange/Cargo.toml`) and the comment of its module (`lib.rs`), which name only STEP, once it is built.

[`AnalysisBodyRef::bounding_box`]: ../kernel/crates/analysis/src/lib.rs
[`AnalysisBodyRef::mass_properties`]: ../kernel/crates/analysis/src/lib.rs
[`AnalysisBodyRef::area`]: ../kernel/crates/analysis/src/lib.rs
[`AnalysisFaceRef::mesh`]: ../kernel/crates/analysis/src/lib.rs
[`Tessellation::samples`]: ../kernel/crates/analysis/src/mesh.rs
[`EdgeRef::largest_tolerance`]: ../kernel/crates/topology/src/handles.rs
[`SurfaceEval::poles`]: ../kernel/crates/geometry/src/eval.rs
[`pm_numerics::LINEAR_RESOLUTION`]: ../kernel/crates/numerics/src/accuracy.rs
[`pm_numerics::classify`]: ../kernel/crates/numerics/src/compare.rs
