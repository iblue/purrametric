# SubD modelling

**Status: signed off on 2026-12-07 by the model, on the user's instruction to sign the plan off itself and to coordinate its implementation. Built (2026-12-08): every stage of section 12 and every tool of section 2; where the code differs from a section, its "as built" notes say so. Open points are at the end; work that meets one of them stops and reports instead of adding a rule.**

It covers the tools, the data structures, the algorithms, the Surfaces, the protocol, the UI, the costs, the tests and the stages of the implementation. The other surface features are in [surface-features.md](surface-features.md), the fill that closes holes in sheets in [meownurbs.md](meownurbs.md), the continuity measurement the tests use in the tab Evaluate (`pm-analysis`, module `continuity`). How code is documented is in [writing-docs.md](writing-docs.md).

## Goal

A designer builds a free-form shape by pushing and pulling a coarse polygonal cage. The result is an ordinary Body of the part: a solid where the cage closes, a sheet where it has a boundary. Its Faces, Edges and Vertices have stable names and take part in Boolean, Fillet, Chamfer, Hollow, Thicken, Offset Surface, Trim Surface, Extend Surface, Knit, Delete Face, meowNURBS, Split Line, Surface Sketch, Mirror, Pattern, Transform, Hole, the STEP export and every tool of Evaluate exactly as the Faces of any other feature do. In the other direction the tools of the cage take Curves, Edges and Faces of every kind the kernel has as their input: profiles and paths, targets to pull onto, edges to match.

## Principle

**1. The cage is the model, the Body is its image.** A feature `Subd` of the part holds one cage (`Cage`, crate `pm-subd`) the way a sketch feature holds its sketch. Editing happens in a mode on the cage alone; regenerating the feature converts the cage into Bodies. Nothing of the Body is edited, and nothing of the cage is derived from the Body.

**2. One surface, defined once.** The surface of a cage is a complex of polynomial patches, each a fixed linear map of the cage vertices near it:

- Where the cage is regular, the patch is the bicubic B-spline of the Catmull-Clark limit surface, exactly.
- Around a vertex where the limit surface is not a finite spline (an irregular vertex: section 5.2), the patches are a **cap** of degree 5: the complex nearest in curvature to the natural bicubic patches of the fan that is G1 across its spokes, joins the surface around it C1 and passes through the limit point of the vertex.

The viewer in the mode, the Body of the feature and every evaluation a tool asks for (limit points, normals, pulls) show this one complex. There is no second definition for display.

**3. Refine until polynomial, then group.** Every case of the conversion (faces that are not quads, irregular vertices next to each other, semi-sharp creases, creases that end, corners) is handled by one rule: the cage is refined locally by the subdivision rules until every cell is either one polynomial piece or the sector of a cap, and cells of one level that continue each other are grouped into rectangles. A rectangle is one untrimmed Face on one NURBS Surface.

**4. Tools are operations on the cage with one contract.** Every tool is one variant of `CageOp`: it takes a cage and its parameters and returns a valid cage or an error that names the elements, never a partly changed cage. Symmetry, freezing and soft selection are not parts of the tools: they are applied by the one function that runs an operation (section 6.1).

**5. Geometry of other features enters as geometry.** `pm-subd` knows no topology. A tool that needs a Face, an Edge or a Body gets its Surface, Curve or a closure that projects onto it from the layer that knows topology (section 6.6).

## Contents

1. Overview
2. Tools
3. What exists and is reused
4. The cage
5. The surface of a cage
6. Operations on the cage
7. The Body
8. The feature, the session and the protocol
9. The UI
10. Costs and performance
11. Tests
12. Stages
13. Open points
14. Sources

## 1. Overview

```text
UI (tab SubD, mode subd)                                    app/packages/ui/src/modes/subd, features/subd-feature.tsx
  cage and surface meshes, picks, manipulator               app/packages/viewer (cage layer)
        │ OpenSubd, EditSubd, PreviewSubd, DragSubd, SelectSubd, UndoSubd, RedoSubd, FinishSubd, CancelSubd
pm-protocol  SubdOp, SubdView, FeatureSpec::Subd            kernel/crates/protocol/src/subd.rs
pm-api       OpenSubd in the session, mapping, file format  kernel/crates/api/src/subd.rs
pm-features  Feature::Subd: references, names, regenerate   kernel/crates/features/src/subd.rs
pm-operations  subd_bodies: patch complex → Bodies          kernel/crates/operations/src/subd.rs
pm-subd      Cage, CageOp, refinement, complex, caps, mesh  kernel/crates/subd   (new crate, beside pm-sketch)
pm-geometry  NurbsSurface, NurbsCurve, Patch (Bernstein)    reused
pm-numerics  Matrix, QR, Cholesky, comparisons              reused
```

`pm-subd` depends on `geometric-algorithms`, `geometry`, `numerics`, `naming`, `errors`, `trace`, `cache` and `arena`, the same set as `pm-sketch` without `font`. In `kernel/layers.toml` it is listed beside `sketch`; `features`, `operations`, `api` and `testing` gain it as a dependency. It names no concept of a higher layer.

The life of a SubD:

1. A primitive or a creation tool of the tab "SubD" inserts a feature `Subd n` and opens it in the mode.
2. The user edits the cage. Every edit is a request with operations; the kernel applies them, keeps the history of the open cage for undo and answers with the changed parts of the cage and of the surface mesh.
3. "Finish" writes the cage into the feature and regenerates the part: the cage becomes Bodies. "Cancel" drops the edits.
4. A double-click on the feature in the tree or on one of its Faces in the 3D view opens it again.

## 2. Tools

The tab "SubD" lists these commands.

### 2.1 Create

Outside the mode each of these inserts a new feature `Subd` with the result as its cage and opens it; inside the mode it adds a component to the open cage.

| Tool | What it does | Parameters |
|---|---|---|
| Box | a closed box of quads | centre or corner on a plane, length, width, height, faces per direction |
| Plane | an open rectangle of quads | plane, length, width, faces per direction |
| Disc | an open disc: a ring of quads around a centre grid, or a ring with a hole | plane, radius, inner radius (0 for none), faces around, rings |
| Cylinder | a tube of quads, its ends open or capped | axis, radius, height, faces around and along, caps |
| Cone | a cone or a truncated cone, its ends open or capped | axis, two radii (one may be 0), height, faces around and along, caps |
| Sphere | a sphere with two poles (fans of triangles) | centre, radius, faces around and along |
| Quadball | a sphere of quads only (a subdivided cube pushed onto the sphere) | centre, radius, faces per side of the cube |
| Torus | a closed torus of quads | axis, two radii, faces around both |
| Face | one face through picked points or existing cage vertices, appended to what it shares vertices with | the points in order |
| Extrude Curves | a strip of quads along curves moved by a vector | curves of sketches or Edges, direction, distance, faces along the curve and along the direction |
| Revolve | curves turned about an axis | curves, axis, angle (full closes the cage), faces along and around |
| Sweep | a profile carried along a path | profile curves, path, faces along both; a second rail optionally (the profile is scaled and turned to stay on both) |
| Loft | a cage through sections | two or more chains of curves, faces along each section and between sections, closed |
| Pipe | a tube around a chain of curves | path, radius, faces around, faces per length, ends open, flat or round |
| From Faces | a cage fitted to four-sided Faces or annuli | Faces, faces per direction |
| Import Mesh | the faces of an OBJ file as a cage | file, whether unwelded edges become creases |

### 2.2 Edit the topology

| Tool | What it does | Parameters |
|---|---|---|
| Extrude | selected faces (as a region or each alone) or boundary edges pushed out, new faces around them | distance or drag, along normals or a direction, region or individual |
| Inset | a ring of faces inside the selected faces | distance or ratio, region or individual |
| Insert Loop | new edge loops across a ring of edges | the ring (by one edge), number of loops, position as a ratio, even spacing |
| Offset Edges | new edges beside selected edges, on one or both sides | the edges, distance as a ratio of the faces beside, side |
| Insert Point | an edge between two points on the boundary of one face: vertices or points on edges | the points, each a vertex or an edge with a ratio |
| Slice | every face a plane crosses is cut along it; one side is optionally deleted | plane, keep both, front or back |
| Subdivide | selected faces split as one refinement step does, the cage vertices kept in place or moved as the step moves them | faces, exact (keeps the surface) or simple (keeps the cage) |
| Bevel | selected edges replaced by a strip of faces | width, segments |
| Bridge | faces between two boundary chains or two sets of faces (which are removed) | the two sets, segments, twist |
| Fill Hole | faces closing a boundary loop | loop, as one face, as a fan, as a grid of quads |
| Weld | selected vertices become one | to the first, the last or the centre; or all selected vertices closer than a distance |
| Stitch | two boundary chains become one: their vertices are paired in order and welded | the two chains, where the welded vertices lie (first, second, middle) |
| Unweld | selected edges are split into two boundary edges each | edges |
| Delete | selected faces removed (edges and vertices: the faces around them) | elements |
| Dissolve | selected edges or vertices removed and the faces around them joined into one | elements |
| Collapse | selected edges shrink to their middle | edges |
| Spin Edge | an edge between two faces turned to the next pair of vertices | edge |
| Duplicate | a copy of the selected faces as a new component | faces, a motion |
| Detach | the selected faces become a component of their own (Unweld along their boundary) | faces |
| Thicken | every vertex copied along its limit normal by a distance; the copy reversed, the boundaries joined by faces | distance, both sides, without sides (an offset copy) |
| Flip | the orientation of a component reversed | component |

### 2.3 Edit the shape

| Tool | What it does | Parameters |
|---|---|---|
| Transform | selected vertices, edges and faces moved, turned and scaled: directly with the handle that stands on every selection or by dragging an element (section 9.4), or by values on the page of the tool; with Alt the drag of a handle extrudes | motion; space Normal, World, View or Selection; pivot |
| Soft Selection | a setting of the handle and of Transform: vertices near the selection follow by a falloff, their share shown on the cage by colour | radius or number of rings, falloff Smooth, Linear or Bulge |
| Slide | selected vertices or edges moved along the edges beside them | ratio |
| Smooth | selected vertices moved toward the average of their neighbours | strength, steps |
| Flatten | selected vertices projected onto a plane | best fit, a chosen plane or a plane through three of them |
| Straighten | selected vertices projected onto a line | best fit or a chosen line |
| Circularize | the vertices of a loop placed on its best-fit circle with even spacing | loop, radius optionally |
| Set Position | chosen coordinates of the selected vertices set to a value or to their average | axes, value |
| Pull | selected vertices moved to the nearest point of chosen Faces or Bodies, as cage points or so that their limit points lie on the target | targets, cage or limit, offset |
| Match | a boundary chain placed so that the boundary of the surface follows a target Curve or Edge; with G1 the surface leaves it tangent to the Face beside the target; associative on request | chain, target, G0 or G1, associative |
| Interpolate | the cage changed so that the surface passes through the positions the selected cage vertices have now | vertices |
| Mirror | selected components mirrored in place at a plane | plane |

### 2.4 Creases

| Tool | What it does | Parameters |
|---|---|---|
| Crease | selected edges become sharp, selected vertices corners | elements |
| Uncrease | selected edges and vertices become smooth; sharpness is cleared | elements |
| Sharpness | selected edges get a semi-sharp crease | 0 to 100 % |

### 2.5 Symmetry

| Tool | What it does | Parameters |
|---|---|---|
| Mirror Symmetry | the component becomes symmetric at up to three planes: one side is kept and the others are its images, welded at the planes | planes, side kept |
| Radial Symmetry | the component becomes symmetric about an axis: one sector is kept and turned | axis, count |
| Clear Symmetry | the images become cage of their own | component |

### 2.6 Selection, display, checking

| Tool | What it does |
|---|---|
| Select Vertices, Edges, Faces, Components | the kinds a click picks; several may be on |
| Loop, Ring | the edge loop or ring through a selected edge, the face loop through two selected faces; also a double-click |
| Grow, Shrink | the selection widened or narrowed by one ring |
| Select Between | the shortest chain of elements between two selected ones |
| Select Similar | all creased edges, semi-sharp edges, boundary edges, irregular vertices, faces that are not quads |
| Select All, Invert, Linked | everything, the complement, the components of the selection |
| Box Select | everything of the kinds that are on inside a dragged rectangle, vertices by position, edges and faces when all their vertices are inside; the object does not hide anything from it, so what lies behind is taken as what lies in front (a click takes the nearest visible element) |
| Freeze, Unfreeze | selected vertices are locked: no tool moves or removes them |
| Display | Box (the cage with flat faces), Smooth (the surface), Both (the surface with the cage over it) |
| Show Patches | the surface coloured by the Faces it will become |
| Check | lists what the conversion will refuse or warn about, with the elements: folds, degenerate faces, automatic corners; and counts irregular vertices, faces that are not quads and boundary loops |
| Export Mesh | the cage, or the surface mesh at the shown resolution, as an OBJ file |
| Finish, Cancel | leave the mode with or without the edits |

### 2.7 Options of the feature

| Option | Values | Meaning |
|---|---|---|
| Faces | Merged (default), Per cage face | |

### 2.8 Not planned, with reasons

| Tool | Why not |
|---|---|
| Automatic quad remeshing and retopology | an algorithm family of its own (field-aligned parametrization); it produces a cage and can join later without touching this design |
| Branched pipe networks | the joint of several tubes needs its own principle (how the hull at a node is meshed); Pipe covers one chain |
| Sculpt brushes | a different interaction model on dense meshes |
| General deformers: bend, twist, taper, flex, cage edit | not specific to SubD; they would be operations on positions and fit the contract of section 6 when wanted |
| Curve networks, Inflate | covered by Loft, Bridge and Fill Hole for what a cage needs |
| Per-end sharpness and fading creases | one sharpness per edge is the rule of the subdivision here (section 5.1); a crease that ends fades over its last edge by that rule |
| Knife along a free polyline | Insert Point and Slice cut along edges and planes; a cut through the inside of faces along a drawn polyline needs a projection principle |
| Draft of a cage, isolate from symmetry, edit by curve, IGA export | Match and Transform cover the uses; isolating contradicts the symmetry model of section 6.4 |
| Erase and Fill, Expand Edges, Ellipsoid, Pyramid, Merge Edge | each is one or two tools of this list: Delete then Fill Hole, Bevel with one segment, Sphere then scale, Cone with four faces around, Stitch |
| G2 at irregular vertices | the caps are G1 (section 5.4) |

## 3. What exists and is reused

| Need | Exists | Where |
|---|---|---|
| the Surfaces of the Body | `Surface::Subd`, a shared cage and its charts. Each chart uses the exact evaluator of `NurbsSurface` for its rational tensor-product B-spline up to degree 11, each direction open or periodic, continued beyond its knots, with boxes, normal cones and derivative bounds per piece; inner knots of multiplicity at most degree − 2 (C2 inside) | `pm-geometry`, `nurbs_surface.rs`, `knots.rs` |
| the Curves of the Edges | `NurbsCurve`; `clamp_ends`, `insert_knot`, `KnotVector::elevated` | `pm-geometry`, `nurbs.rs`, `knots.rs` |
| Bernstein form and products | `Patch`, `Segment`, `bernstein_product`, `binomial` | `pm-geometry` `bernstein.rs`, `pm-numerics` `bernstein.rs` |
| dense linear algebra for the cap tables | `Matrix`, `QR` with `rank`, `solve` and `null_space`, `Cholesky` | `pm-numerics`, `linalg.rs` |
| storage with O(1) clones and a diff between versions | `Arena` (`diff`, `same_version`), `PersistentMap` | `pm-arena` |
| building topology | `World::add_body`, `add_shell`, `add_vertex`, `add_edge`, `add_face` with `LoopSpec` and `LaneSpec` | `pm-topology` |
| a mode that edits the content of a feature with its own history, drags and previews | the open sketch: `OpenSketch`, `SketchHistory`, the requests `OpenSketch` … `CancelSketch` | `pm-api` `session.rs`, `pm-sketch` `history.rs` |
| names of the elements of a feature's content | `Name::numbered(owner, kind, number)`, as for the entities of a sketch | `pm-naming` |
| names of the Faces a feature creates, telling same-named objects apart, Edges and Vertices named at the end | `creator.created(role, sources)`, the `Namer` | `pm-features` |
| incremental face meshes on the wire | `ModelView` with `FaceMesh` per changed Face, `F32Buffer`, `U32Buffer` | `pm-protocol` `model.rs`, `envelope.rs` |
| the nearest point on Faces and Curves | the certified distance of Measure, projection onto Curves and Surfaces | `pm-analysis` `distance.rs`, `pm-geometric-algorithms` |
| resolving references to Curves, Edges, Faces | `Regeneration::resolve_among`, `State::curve_of` | `pm-features` |
| curves of sketches and Edges as chains | the boundary chains of Planar Surface and meowNURBS, `EdgeChain` | `pm-operations` `chains.rs`, `planar.rs` |
| the tab, the commands, the mode registry, feature modules, the tool registry of the sketcher as a pattern | `COMMAND_TAB_PANELS`, `MODES`, `ModeController`, `feature-module.ts`, `tool-registry.ts` | `app/packages/ui` |
| handles dragged in the 3D view | `handles.ts`, `parameter-marks.ts` | `app/packages/ui/src/modes` |
| the check of a result | the check at the end of every feature (`pm-topology` `check.rs`, `pm-analysis` `check.rs`), part tests, the STEP round trip, Evaluate › Continuity | `pm-testing` |

New are: the crate `pm-subd`; one operation and one feature; the requests and views of the mode; a cage layer in the viewer (lines, points and faces of the cage with picking, which the viewer cannot draw today in the thousands the overlay would need); the mode, its tools and the manipulator in the UI.

Before a function is written in `pm-subd`, the implementer searches `pm-geometry` and `pm-numerics` for it: converting a uniform B-spline to Bernstein form, raising a degree, extracting an iso-curve, a best-fit plane, line and circle, and the limit-independent linear algebra are expected to exist or to belong there, public, not in `pm-subd`.

## 4. The cage

### 4.1 Elements

A cage is a polygonal mesh: vertices with positions, edges between two vertices, faces with three or more vertices in order. It may have several connected components. A face with four vertices is a quad; quads are the normal case and everything else is refined away by the conversion (section 5.2).

**Tags.**

| Element | Tag | Meaning |
|---|---|---|
| edge | `Sharpness::Smooth` | the surface is smooth across the edge |
| edge | `Sharpness::Semi(s)`, 0 < s ≤ `SHARPNESS_MAX` | sharp for the first s refinement steps, smooth after: a rounded crease, tighter with larger s |
| edge | `Sharpness::Crease` | the surface has a sharp Edge along it |
| vertex | `corner: bool` | the vertex is a sharp point: the surface passes through it and no crease runs smoothly through it |
| vertex | `frozen: bool` | no operation moves or removes the vertex |

A boundary edge (one face) behaves as `Crease` whatever its tag; the tag is kept and applies again once the edge has two faces.

`SHARPNESS_MAX` = 4: each unit of sharpness halves the radius of the rounded crease and doubles the number of knot lines a cell beside it needs in each direction (section 5.3); at 4 the radius is a sixteenth of the face width and a cage face beside the crease has 16 × 16 pieces, beyond that the crease is sharp to the eye and costs 4 times more per unit. The UI shows s as a percentage, s / `SHARPNESS_MAX`.

### 4.2 The kind of a vertex

The kind of a vertex follows from its tag and the edges around it; it is never stored. A **sharp edge** is a boundary edge or an edge tagged `Crease`.

| Sharp edges at the vertex | `corner` | Kind |
|---|---|---|
| 0 | no | smooth |
| 1 | no | dart: a crease ends here |
| 2 | no | crease: the crease runs through smoothly |
| 3 or more | any | corner |
| any | yes | corner |
| 2, and one of the two sectors between them has exactly one face | no | corner (automatic) |

The last row: a face whose two edges at a vertex both lie on one smooth crease curve would have a corner of 180°, a patch without a normal there. A crease that turns around a single face is therefore sharp at the turn. Check (section 2.6) lists the automatic corners.

A **sector** of a vertex is a maximal run of faces around it between two sharp edges, or all its faces if it has at most one sharp edge.

### 4.3 Invariants

Established by the constructors and kept by every `CageOp`; `Cage::check` verifies them and the tests run it after every operation.

1. Every face has at least 3 and at most `FACE_SIDES_MAX` distinct vertices; every edge has two distinct vertices; between two vertices there is at most one edge.
2. **Manifold.** Every edge has one or two faces. The faces around every vertex form one fan: a closed cycle, or one open run between two boundary edges. No isolated vertices or edges.
3. **Oriented.** The two faces of an edge run through it in opposite directions.
4. Every vertex has at most `VALENCE_MAX` edges.
5. Every position is finite and inside the box of the model space (`pm-numerics`).
6. The sharpness of a semi-sharp edge lies above 0 and at most at `SHARPNESS_MAX`.
7. The symmetry of a component, if any, satisfies section 6.4.

`VALENCE_MAX` = 32 and `FACE_SIDES_MAX` = 32: a cap table has about (12 n)² entries for valence n and its solve costs O(n³) (section 5.4); 32 covers the poles of spheres with 32 faces around, and a higher valence has no use the surface survives (the curvature at the vertex degrades with n). A primitive that needs more faces around a pole builds its pole from a disc of quads instead.

Positions that make the surface fold or collapse are not invariants of the cage: the cage stays editable, and the conversion reports them (section 7.4).

### 4.4 Data structure

```rust
pub struct Cage {
    vertices: Arena<CageVertexId, CageVertex>,
    edges: Arena<CageEdgeId, CageEdge>,
    faces: Arena<CageFaceId, CageFace>,
    numbers: CageNumbers,          // number → id per kind (PersistentMap), next number per kind
    symmetries: Vec<Symmetry>,     // section 6.4
    topology: Cache<Arc<CageTopology>>,
}
pub struct CageVertex { number: u32, position: Vec3, corner: bool, frozen: bool }
pub struct CageEdge   { number: u32, vertices: [CageVertexId; 2], sharpness: Sharpness }
pub struct CageFace   { number: u32, corners: SmallList<CageVertexId, 4> }
```

- **Storage** is three arenas of `pm-arena`. A clone is O(1) and shares everything unchanged, so the history of the open cage holds one cage per step; `Arena::diff` between two versions lists what changed, which drives the incremental update of section 10.
- **Numbers** are the identity that survives a file and that names are made of, as the numbers of the entities of a sketch: an element gets the next number of its kind when it is created and keeps it; a number is never reused in a cage. The name of an element is `Name::numbered(Some(feature), Token::CageVertex | CageEdge | CageFace, number)`, shown as "Subd 1 / Face 12". Ids of the arena are the handles inside a session.
- **Adjacency** is not stored in the elements. `CageTopology` is the dense half-edge index of a version, built once per version of the topology in O(elements) and cached: per half-edge its origin, next, previous, twin, edge and face in flat arrays indexed by a dense number, per vertex one outgoing half-edge, per face one half-edge. It holds connectivity only: an operation that changes only positions, tags or frozen flags keeps the index. The kind of a vertex and its sectors depend on tags and are computed from the index and the tags when asked, in O(edges at the vertex). Operations and the conversion walk the index; inner loops touch no arena and allocate nothing.

**Cost.** A vertex is 40 bytes, an edge 24, a face 32 (four corners inline), plus the overhead of the arenas; the index is 24 bytes per half-edge. A cage of 10⁴ faces (about 10⁴ vertices, 2 · 10⁴ edges, 4 · 10⁴ half-edges) is about 1.2 MB with its index and 2 MB with its number maps. A step of the history that moves 100 vertices costs the changed leaves of one arena, a few KB.

### 4.5 The file

The feature stores its cage as lists in the order of the numbers: vertices (number, position, corner, frozen), faces (number, the numbers of their vertices), every edge (number, the numbers of its two vertices, sharpness) and the next number of each kind. Every edge is listed, tagged or not, because its number is part of its name and no rule could give the same numbers back after edits. Reading checks the invariants and refuses a file that violates them with the element (`Cage::content`, `Cage::from_content`).

## 5. The surface of a cage

### 5.1 Refinement rules

One refinement step replaces a mesh by a finer one: a **face point** per face, an **edge point** per edge, a **vertex point** per vertex; every face of n sides becomes n quads (face point, edge point, vertex point, edge point). These are the rules of Catmull and Clark with the creases of DeRose, Kass and Truong in the form OpenSubdiv calls uniform, so that cages exchanged with tools built on it mean the same surface.

Write s(e) for the sharpness of an edge as a number: 0 for `Smooth`, s for `Semi(s)`, ∞ for `Crease` and for a boundary edge. The two halves of an edge inherit max(s − 1, 0); new edges inside a face are smooth. A corner tag stays on its vertex point.

| Point | Rule |
|---|---|
| face point | the average of the vertices of the face |
| edge point, s(e) = 0 | E₀ = (v₀ + v₁ + f₀ + f₁) / 4, with the face points of its two faces |
| edge point, s(e) ≥ 1 | E₁ = (v₀ + v₁) / 2 |
| edge point, 0 < s(e) < 1 | (1 − s) E₀ + s E₁ |
| vertex point, rule Smooth | ((n − 2) v + (Σ neighbours) / n + (Σ face points) / n) / n, n the number of edges |
| vertex point, rule Crease | (a + 6 v + b) / 8, a and b the other ends of its two sharp edges |
| vertex point, rule Corner | v |

The rule of a vertex at a level is chosen by the number k of its edges with s > 0 at that level: Smooth for k ≤ 1, Crease for k = 2, Corner for k ≥ 3, for a corner tag and for the automatic corner of section 4.2 (which is decided on the cage and stays). Where the rule at the level, R, differs from the rule at the next level, R′ (computed from the inherited sharpness), the vertex point is the blend (1 − w) R′(v) + w R(v), with w the mean of the sharpness of the edges that are sharp at this level and smooth at the next (each between 0 and 1). This is the only place the rule depends on two levels.

Consequences used below:

- After ⌈s⌉ steps a semi-sharp edge is smooth. A mesh without finite sharpness is refined by rules that depend only on kinds and connectivity.
- After one step every face is a quad, every new vertex has four edges, and an edge point lies on a sharp edge only if its edge was sharp.
- In a part of the mesh that is a regular grid of quads without tags, a step is the knot insertion of the uniform bicubic B-spline with the mesh as its control net. The same holds along a crease or boundary with the phantom row 2 P₀ − P₁ beyond it, and at a corner with one face with the phantom point 4 P₀₀ − 2 P₁₀ − 2 P₀₁ + P₁₁.

### 5.2 Regular and irregular vertices

A vertex is **regular** at a level if all finite sharpness around it has decayed and each of its sectors is one of:

| Kind of the vertex | Regular sector |
|---|---|
| smooth | the whole cycle with four faces |
| crease | two faces |
| corner | one face |

Every other sector is irregular, and so is every sector of a dart. Around a regular vertex the surface is a finite bicubic spline; around an irregular sector it is an infinite sequence of ever smaller spline rings and has no finite spline form, so the sector gets a cap (section 5.4).

### 5.3 Cells and levels

**Rule: the surface is built from cells. A cell is a quad of the cage refined to some level ≥ 1; a cell at an irregular sector of one of its corners is a cap cell, every other cell is a regular cell. A cell is refined further exactly until this holds:**

1. **Polynomial:** no edge at a corner of the cell has finite sharpness left. A cell of level 1 whose 12 edges at its corners carry at most the finite sharpness s on the cage is split into the uniform grid of level max(1, ⌈s⌉). A boundary edge has s(e) = ∞ whatever its tag (section 5.1): a tag on it changes neither the level nor the surface, and acts only once a face is added beside it.
2. **Isolated:** a cap cell has exactly one irregular corner, its three other corners are regular, and the eight vertices around each of those are present at its level. Level 1 achieves this for a cage of quads; a cell of level 1 with two irregular corners (the face point of a face that is not a quad, next to an irregular cage vertex: the pole of a sphere) is split once more.
3. **One level per fan:** all cap cells of one sector have the same level, the highest any of them needs by 1 and 2. The remaining children of the split cells of the fan are regular cells of that level.

The level of every cell is thus a function of the cage near it, not of an order of processing. Level 1 is computed for the whole cage, one step in O(elements); the points of deeper levels are computed only around the cells that need them, by applying the rules of 5.1 to the part of the mesh around those cells, wide enough that the points used are those of the whole mesh.

A regular cell at level ℓ has a 4 × 4 net of level-ℓ points (with phantom points beyond sharp edges) and is the bicubic B-spline patch of that net: one polynomial piece. It is an exact piece of the Catmull-Clark limit surface.

| Situation | Cells |
|---|---|
| a quad whose four vertices are regular, no sharpness near | 4 regular cells of level 1 (the same surface as the one patch of the cage face) |
| a quad at a smooth vertex of valence 5 | 1 cap cell and 3 regular cells of level 1 |
| a triangle | 3 cells of level 1, all cap cells of its face point (valence 3) if its vertices are regular |
| a triangle of the fan at the pole of a sphere | level 2: the pole and the face point each get cap cells of level 2, the rest are regular cells of level 2 |
| a quad beside an edge of sharpness 2.5 | level 3: 4 × 16 regular cells |
| a quad at a dart whose crease has sharpness ∞ | cap cell at the dart, level 1 |
| the six quads of a cube | 24 cap cells of level 1 and no regular cell: the surface is caps only, which is valid (section 13, point 2) |
| a triangle with a boundary or creased side | the cap cells of its face point have outer sides on the sharp edge: their nets take phantom points beyond those sides |

### 5.4 Caps

A cap covers the cap cells of one irregular sector: k cells in a fan around the vertex V. The fan is **closed** (a smooth vertex or a dart: the k = n cells of the cycle) or **open** (a sector between two sharp edges). The edges from V between neighbouring cells are the **spokes**: k of them in a closed fan, k + 1 in an open one, of which the first and the last are sharp.

**Frames.** Each cell has a 4 × 4 net of points like a regular cell, except that the point diagonally across V does not exist when the sector is irregular. Converting the net to Bernstein form (per direction b₀ = (P₋₁ + 4 P₀ + P₁) / 6, b₁ = (2 P₀ + P₁) / 3, b₂ = (P₀ + 2 P₁) / 3, b₃ = (P₀ + 4 P₁ + P₂) / 6, with V at index 0 and the rows −1 taken from the neighbouring cell across each spoke, or the phantom row beyond a sharp spoke) gives 15 of the 16 Bézier points of a bicubic patch without using the missing point; only b₀₀ needs it. With b₀₀ set to the **limit point** of V, each cell has a bicubic patch, its **frame**. The frames of a fan:

- share their control points along every spoke (C0),
- along the two outer sides of each cell agree with the limit surface in position, first and second derivative across the side (those depend only on three rows of points on regular vertices, which evolve under refinement as in a regular grid),
- along a spoke have opposite cross differences at the indices 1, 2 and 3: they are C1 across the spoke except at V.

The limit point of V is the left eigenvector for the eigenvalue 1 of the refinement matrix of its fan (the map from V and the other vertices of its faces to the same points one level finer), normalized to sum 1. It is computed with the table of the fan by one linear solve, for every kind of vertex by the same code, and equals the known closed forms: (n² V + 4 Σ edge neighbours + Σ face neighbours) / (n (n + 5)) for a smooth vertex of valence n, (a + 4 V + b) / 6 on a crease, V at a corner.

**Rule: the cap of a fan is the family of patches P₀ … P_{k−1} of degree 5 × 5, one per cell, that is nearest in curvature to the frames T₀ … T_{k−1} (the frames raised to degree 5): with δᵢ = Pᵢ − Tᵢ it minimizes Σᵢ ∫∫ |∂ᵤᵤδᵢ|² + 2 |∂ᵤᵥδᵢ|² + |∂ᵥᵥδᵢ|² over the unit squares, subject to:**

1. **Outside:** the two outer layers of control points of each patch are those of its raised frame (indices 4 and 5 in either direction). The cap joins everything around it C1 and has the boundary curves of the limit surface.
2. **Centre:** all patches meet at the limit point of V.
3. **Spokes:** each spoke is a curve of degree 4, shared by the two patches beside it. A sharp spoke of an open fan is the boundary curve of its frame (a cubic, the crease curve of the limit surface) and is not changed.
4. **G1:** across every smooth spoke, with P the patch for which the spoke runs along u at v = 0 and P⁻ the patch for which it runs along v at u = 0,

   ∂ᵥP(u, 0) + ∂ᵤP⁻(0, u) = 2 c (1 − u)² ∂ᵤP(u, 0),

   with c = cos φ and φ the angle of the fan in the table below. At the crease spoke of a dart only the value of this identity at u = 0 is required (the tangent plane at V is common, the crease is sharp beyond it).

| Fan | k | φ | Sharp spokes |
|---|---|---|---|
| smooth vertex of valence n ≠ 4 | n, closed | 2π / n | none |
| dart of valence n | n, closed | 2π / n | one, shared by the first and the last cell, free |
| sector of k ≠ 2 faces at a crease vertex | k, open | π / k | first and last, fixed |
| sector of 3 faces between two sharp edges at a corner (the inner corner of an L, a crease that turns at a vertex of four faces) | 3, open | π / 2 | first and last, fixed |
| any other sector of k ≥ 2 faces between sharp edges at a corner | k, open | none | all: see below |
| the whole ring of k faces around a corner without a sharp edge (a corner tag on a vertex inside the surface) | k, closed | none | all: see below |

The factor (1 − u)² makes the identity hold to first order at the outer end of a spoke, where the frames are C1 and have compatible twists; with it the right side has degree 5 exactly when the spoke has degree 4, which is why the spokes have that degree and the patches degree 5. Holding the outside to second order as well (three fixed layers) leaves a spoke no freedom at degree 5, and at degree 6 has no solution for even n: the alternating sum of the second control points of the spokes would be fixed by the data.

With φ = π / 2 (c = 0) the spokes run straight through V: the sector of three faces at a corner is built as the L of three patches a spline modeller would build, its inner spokes continuing the creases. The same c = 0 with four faces around a smooth vertex or two at a crease is the regular case, where the frames satisfy every constraint and the cap is the frames; those sectors get no cap.

**In Bernstein form.** Write b_{j,l} for the control points of P, b⁻_{j,l} for those of P⁻, q₀ … q₄ for the control points of the spoke as a quartic, and s_j for the spoke as a quintic (s₀ = q₀, s_j = (j / 5) q_{j−1} + (1 − j / 5) q_j, s₅ = q₄; b_{j,0} = b⁻_{0,j} = s_j). The outer data fix q₄ = T₅₀ and q₃ = (5 T₄₀ − T₅₀) / 4. The identity is, per coefficient j,

(b_{j,1} − s_j) + (b⁻_{1,j} − s_j) = (8 c / 5) w_j (q_{j+1} − q_j), j = 0 … 3, with w = (1, 3/5, 3/10, 1/10),

and holds identically for j = 4, 5 by constraint 1. For j = 0 it reads (q⁺₁ − q₀) + (q⁻₁ − q₀) = 2 c (q₁ − q₀) with the neighbouring spokes: the first control points of the spokes are an affine image of a regular fan of angle φ, so the patches share a tangent plane at V.

**Unknowns and solve.** Per smooth spoke q₁ and q₂; per cell the nine points b_{j,l} with j, l in 1 … 3. Everything else is data. The constraints are linear equations C x = D t in the unknowns x and the frame points t, the objective is a quadratic form made of the Gram matrices of the Bernstein basis and of its first and second derivatives per direction (for the basis itself G_{ij} = C(5,i) C(5,j) / (11 C(10, i+j))). The form has no null direction under the constraints: a difference without second derivatives is affine per patch, and it vanishes with its first derivative across on the outer sides. The minimizer is linear in t: x = X t. X is computed by the null-space method with `pm-numerics`: a particular solution and the null space N of C from its rank-revealing QR (C is short of full rank by 2 for every closed fan and by 1 for a crease sector, consistently), then the reduced normal equations in N by Cholesky. Composed with the map from the points of the fan to the frames, it gives the **table** of the fan: the control points of the cap as fixed weights of the mesh points around V. A table depends only on the row of the table above and k, is built on first use and cached for the process; building the table for k = 32 solves a system of about 350 unknowns. For a crease sector the centre is the point of the crease curve, (a + 4 V + b) / 6, which the two sharp spokes of the frames already share; the table reads it from them.

**Corners.** At a corner with a sector of two faces or of four and more, no fixed fan of angles maps onto the sector for every position of its creases (two creases meeting at nearly a straight angle with different speeds have no symmetric G1 fan), and the limit surface itself has no tangent plane there. **Rule: such a sector is its frames: every spoke of it is sharp over the cap cell.** The Edges along those spokes are sharp at V and become smooth at their far end. The same holds for the ring of faces around a corner tag on a vertex without a sharp edge: its spokes are smooth edges of the cage, so the rows of its frames beyond a spoke are those of the neighbouring cell, and the surface leaves the sharp point smoothly along every spoke. This is the one place the surface is not G1 away from tagged edges; Check counts these sectors.

**Why curvature.** The frames have the curvature of the limit surface along their outer sides and a fair shape inside; what they lack is a common tangent plane along the spokes near V. A cap that is merely near them in position buys that tangent plane with ripples that cost little distance and much curvature: measured on fans sampled from a sphere, a paraboloid and a saddle, the nearest cap in position had Gaussian curvature of the wrong sign along the spokes for valence 3 and from valence 6 or 7 on, where the frames themselves keep the sign up to valence 7 to 10. The nearest cap in second derivatives keeps the sign wherever the frames do, to within one valence, and its curvature across its outer sides differs from the surroundings' by a tenth of what the other left. Norms of first or third derivatives, energies of the cap alone and a lexicographic "first C2 to the surroundings, then fairest" were measured with it; none kept the sign as far (the survey is kept as tests beside the caps).

**What a cap guarantees:** G1 across its spokes exactly (to rounding), C1 to its surroundings, the limit point at V, dependence on the fan only, affine invariance (the weights of every control point sum to 1), and the symmetry of the fan. It does not reproduce the Catmull-Clark limit surface inside the cap cell: there the limit surface has no curvature bound for n > 4 and a flat spot for n = 3, and the cap is the surface. The patches are regular (their normal does not vanish) for fans that do not fold; a cap that folds is an error of the conversion (section 7.4).

### 5.5 Rectangles

**Rule: two regular cells of one level belong to the same Face if they share an edge that is not a cut. The cuts are the smallest set of cell edges that contains**

1. **every sharp edge,**
2. **every edge between two cells that are not both regular cells of one level** (a cap cell beside a regular cell, a change of level),
3. **with the option "Per cage face": every edge that lies on a cage edge,**

**and is closed under going straight on: if an edge at a vertex is a cut, the edge opposite to it at that vertex is a cut as well, wherever the two cells beside that opposite edge are regular cells of one level.**

"Opposite" exists at a vertex of four cell edges. The set is a least fixed point, so it does not depend on the order in which edges are visited.

Every group this rule leaves is a rectangle of cells, or a band that closes on itself in one direction (a tube), or in both (a torus): a group with a reflex corner would have two cuts ending at that corner whose continuations run through the group. Walked on the grid, a group is a product of two intervals with a lattice of translations that close it; a group is one periodic Surface exactly when that lattice is made of whole periods along the two directions. A tube always is. A torus whose lattice is any other (walking once around one way arrives shifted along the other; it has fewer cells than the product of its two shortest periods) is cut along the straight line of cell edges through its edge with the smallest key: that leaves one Face periodic along the line, whose two rims are one ring Edge with both its Lanes in this Face. Around an irregular vertex the cuts leave the corners of the fan of cap cells in both directions; they divide what surrounds the fan into a strip along the continuation of every spoke and a quadrant between two strips. In a cage of well-arranged quads these cuts run from irregular vertex to irregular vertex and the Faces are the large patches a designer sees in the cage; in a disordered cage they become small, down to single cells.

A rectangle of m × n cells of level ℓ is one bicubic `NurbsSurface` with m × n knot intervals of width 1 (one unit per cell): its control net is the (m + 3) × (n + 3) net of level-ℓ points over and around it, with phantom points beyond sharp sides, brought to clamped knots by knot insertion at the ends; a direction in which the band closes is periodic. A cap cell is one `NurbsSurface` of degree 5 × 5 with a single knot interval, or of degree 3 × 3 for a frame at a corner. Every Face is untrimmed: its boundary is the boundary of its knot rectangle.

### 5.6 The complex

`Complex` is what the conversion returns: geometry and its incidences, no topology of the kernel.

```rust
pub struct Complex { components: Vec<Component>, faces: Vec<ComplexFace>, edges: Vec<ComplexEdge>, vertices: Vec<Vec3> }
pub struct Component  { faces: Range<usize>, closed: bool }
pub struct ComplexFace { surface: NurbsSurface, key: CellKey, kind: FaceKind, sides: [Vec<SideEdge>; 4], reversed: bool }
pub struct ComplexEdge { curve: NurbsCurve, range: Range, ends: Option<[usize; 2]>, sharp: bool }
pub struct SideEdge    { edge: usize, forward: bool }
pub enum  FaceKind    { Rectangle, Cap { vertex: CapVertex }, CornerFrame { vertex: CapVertex } }
pub struct CellKey    { face: u32, corner: u32 }   // numbers of a cage face and of one of its vertices
```

- **Vertices** of the complex are the corners of its Faces, including a corner of one Face that lies on a side of another where levels change or a rectangle ends beside a longer one.
- **Edges** are the pieces of the sides of Faces between two such vertices; a side without a vertex (the rim of a tube) is a ring edge with `ends: None`. The Curve of an edge is the iso-curve of the surface of one of its Faces along that side, of the Face with the lower degree (a cubic beside a cap), else of the Face with the smaller key. Both Faces contain it exactly: they are the same polynomial along it. `sharp` is set for cage creases, for boundaries and for the spokes of corner frames.
- **Sides** list the edges along each side of the knot rectangle in order; the curve of a Lane in the parameter plane is the straight line of that side.
- **`reversed`** tells that the normal of the surface (S_u × S_v) points against the orientation of the cage.
- **Key.** A level-1 cell is the quarter of a cage face at one of its vertices and is identified by the numbers of both. The key of a rectangle is the smallest key among its level-1 cells (by face number, then vertex number); the key of a cap cell is that of its level-1 cell.
- **Components** follow the components of the cage; `closed` is true where a component has no boundary edge.

### 5.7 Stencils: the surface as a linear map

For a fixed cage topology with fixed tags, every control point of every Face is a fixed weighted sum of cage vertex positions. The conversion is therefore split:

- **`Layout`** (depends on connectivity and tags only): the levels of the cells, the cuts, the Faces with their sides and keys, and for every refined point any Face needs its **stencil**, the list of (cage vertex, weight). It is built by running the rules of 5.1 on stencils instead of positions: the refinement code is generic over the point type (`RefinePoint` of `pm-subd`: a zero and adding a scaled point, which every `VectorSpace` of `pm-numerics` has and a sparse stencil has too), instantiated for `Vec3` and for `Stencil`. A cap stores the indices of the points of its fan and a shared reference to its table; nothing of a table is copied per cap.
- **`Layout::surface(positions)`**: stencils times positions give the refined points, the nets and the caps, then the `NurbsSurface`s, Curves and vertices of the `Complex`. Per Face it is a few hundred multiply-adds.
- **`Layout::update(previous, moved)`**: after an edit that changes positions only, every Face that uses a refined point whose stencil holds a moved vertex is rebuilt, with the proof of regularity only for the pieces of its surface whose control points moved, and so are its Edges and vertices; all others are shared with the previous surface. Only the Faces of the cage at a moved vertex are checked for coinciding corners, and only the components of the cage with a moved vertex have their volume summed again. `Layout` keeps the inverse index (cage vertex → refined points and Faces of the cage; refined point → Faces; component → Faces of the cage; Face → Edges and vertices it owns) for this.

The layout is cached in the cage beside its `CageTopology`, keyed by the versions of the edge and face arenas and of the tags.

**Queries** on a surface, used by tools, by the display and by tests:

| Query | Result |
|---|---|
| `limit_point(vertex)`, `limit_normal(vertex)` | the point and the normal of the surface at a cage vertex: from the table of its fan if it is irregular, from its patch otherwise; no normal at a corner frame |
| `evaluate(face, s, t)` | point and derivatives at a place of a cage face, (s, t) in its unit square (a face that is not a quad: in the square of one of its quarters) |
| `locate(face, s, t)` | the Face of the complex and its (u, v) there |
| `mesh(density)` | section 10.2 |

### 5.8 Cases

| Cage | Surface |
|---|---|
| a regular grid of quads, open | one rectangle, bicubic, its boundary the cubic splines of the boundary vertices; the corners of the grid are corners |
| a tube of quads | one Face periodic in one direction with two ring Edges |
| a torus of quads | one Face periodic in both directions, without Edges |
| a torus of quads whose rings close with a shift | one Face periodic in one direction, cut along one line of edges: one ring Edge with both Lanes in the Face, no Vertices |
| a corner tag on a vertex inside the surface | the cells around it are corner frames, the Edges along its spokes sharp at the vertex |
| a cube (8 vertices of valence 3) | 24 cap cells of level 1 in 8 caps, 48 Edges (24 spokes, 24 between caps), 26 Vertices |
| a box of 3 × 3 × 3 faces | 8 caps of 3 cap cells; rectangles between them |
| a sphere with poles of 12 triangles | per pole one cap of 12 cells and 12 caps of 3 cells (the face points of the triangles), all of level 2; rectangles elsewhere |
| a creased edge loop on a grid | the crease is a chain of sharp Edges; rectangles end at it on both sides |
| a creased rectangle of edges on a grid | its four turning vertices are automatic corners: inside one regular cell each, outside a cap of three cells with c = 0 |
| a crease that ends inside a grid | a dart: a cap of four cells of which the crease spoke is sharp |
| an edge loop of sharpness 2 on a grid | no sharp Edge; the cells beside the loop are of level 2 and form bands of 2 cells width on each side, each one rectangle per run |
| a boundary vertex with three faces | a cap of three cells, open, φ = π / 3 |
| a corner tag on a boundary vertex with two faces | two corner frames, the edge between them sharp at the vertex |
| a face of five sides among quads | its face point is a smooth vertex of valence 5: a cap of five cells of level 1 |
| two components | two components of the complex, converted independently |

## 6. Operations on the cage

### 6.1 The contract

```rust
pub enum CageOp { /* one variant per tool of section 2, with its parameters */ }
pub struct Applied { pub cage: Cage, pub created: Elements, pub selection: Elements }
impl Cage { pub fn apply(&self, op: &CageOp, context: &dyn GeometrySource) -> Result<Applied, CageError>; }
```

`apply` is the only way a cage changes. It never changes its input. In order:

1. **Expand** every symmetric component the operation touches (section 6.4) and carry the operation into it; an operation that only moves vertices runs on the domain alone, and one that builds and then moves runs its building part on the expanded cage and its moving part on the domain.
2. **Run** the operation on the expanded cage. Each operation is a function of its own module, `ops/<name>.rs`, that builds the new cage from the old one through a `CageBuilder` (add, remove and replace elements; it assigns numbers and keeps the arenas consistent).
3. **Frozen vertices:** a frozen vertex the operation moved gets its old position back; an operation that removed one fails with `CageError::Frozen`.
4. **Fold** every symmetric component back (section 6.4).
5. **Check** the invariants of section 4.3. A violation after a successful run is a bug of the operation (`Bug::raise`), not an error of the user; what the user can cause (a weld that would make an edge of three faces) is detected by the operation and returned as `CageError` with the elements.

`created` lists the new elements and `selection` what the tool leaves selected (the faces an Extrude moved, the loop an Insert Loop made), so that the next drag continues the tool.

Parameters are lengths in millimetres, ratios in 0 … 1, angles in radians, and elements by their handles. A length that depends on what it is measured on is always measured the same way: a distance of Inset, Bevel and Offset Edges is measured in the face from the edge, perpendicular to it.

### 6.2 Topological rules shared by the tools

| Term | Definition |
|---|---|
| edge ring through an edge | from the edge to the opposite edge of each quad beside it, in both directions, until a face that is not a quad, a boundary, or the start |
| edge loop through an edge | at each end with four edges on to the edge opposite (the one sharing no face with the current one), until a vertex with another number of edges, a boundary vertex, or the start; a boundary edge continues along the boundary |
| face loop through two adjacent faces | the quads of the edge ring through their common edge |
| boundary chain, boundary loop | boundary edges joined at boundary vertices, open or closed |
| region | a set of faces; its boundary edges are the edges with exactly one face of the set |
| splitting a vertex | where removing faces leaves the faces around a vertex in several fans, the vertex is replaced by one vertex per fan |
| degenerate leftovers | after a merge of vertices: a face with fewer than three distinct vertices is removed, two edges between the same vertices become one (their faces must then be two at most) |

A vertex with exactly two edges inside the surface (not on a boundary) is removed by the operation that leaves it, its two edges becoming one: refinement has no rule that keeps it meaningful. The removal runs after the result of the operation has been found valid, so it never hides an invalid one. A component that is two faces on the same vertices (what is left of a tetrahedron when one of its edges collapses) consists of such vertices only and disappears with them: it encloses nothing.

### 6.3 The operations

**Creation.** A **chain fitted to a Curve** is the one function all tools that take Curves use: for a Curve over a range and a count m it returns m + 1 cage points (m for a closed Curve) such that the cubic B-spline they define, which is the boundary or crease curve of the surface, passes through the points of the Curve at equal fractions of its arc length. It solves the tridiagonal system (1, 4, 1) / 6 (cyclic for a closed Curve; the end points are the ends of the Curve). A chain of several Curves is fitted piece by piece between its kinks, by the rule of the tangent chains of the kernel; a kink becomes a cage vertex whose edges across the chain are creased. The nominal sizes of round primitives hold for the surface the same way: the limit points of the cage vertices lie on the nominal circle, sphere or torus (for a ring of m vertices the cage radius is R · 6 / (4 + 2 cos(2π / m))). Box and Plane take their sizes on the cage.

| Operation | Rule |
|---|---|
| Box, Plane, Disc, Cylinder, Cone, Sphere, Quadball, Torus | the grids of section 2.1. A Disc without a hole is a ring of n faces around a middle, for every n ≥ 3, by the rule below the table; the caps of Cylinder and Cone and the flat and round ends of a Pipe are such discs, joined along a creased rim (a flat end) or without a crease (a round end). A Cone with radius 0 ends in a fan of triangles at a corner vertex. Sphere: rings of quads between two fans of triangles. Quadball: the surface of a box of quads pushed onto the sphere by the map that balances the areas. The round primitives are built on their nominal shape and then solved (the limit solve below) so that the limit point of every vertex lies at its nominal place; between the limit points the surface is off the nominal shape by what a cubic spline through them is (measured at radius 10 with the default counts: 6 · 10⁻⁴ for a ring of 16, 3 · 10⁻² for a sphere of 16 × 8) |
| Face | one face through the given vertices; a point that is no vertex becomes one. Fails with `NotManifold` if an edge would get a third face, `Orientation` if it would run against its neighbour |
| Extrude Curves | the fitted chain and its copy moved by the vector, rows between them |
| Revolve | the fitted chain turned in equal steps, each ring placed by the radius rule above; a point of the chain on the axis becomes one vertex with a fan of triangles, smooth where the chain meets the axis at a right angle and a corner otherwise; a full turn closes the rings |
| Sweep | the fitted profile carried along the fitted path in the frame the Sweep feature uses for rigid profiles; a closed path in space whose frame comes back turned about the tangent at its start has the turn taken away evenly along its length by a twist, so that the last row meets the first; with a second rail the profile is scaled and turned about the path so that its marked point lies on the point of the rail at the same share of its length. Before the profile is fitted the tool refuses (`Cage.SweepFolds`) a profile whose surface those rows fold over itself, by the rule below the table, the decision that sits with the motion of a sweep |
| Loft | every section fitted with the same count, from corresponding start points (the first point of each chain as chosen; for closed sections the point nearest to the start of the previous section), rows between sections by fitting chains through corresponding points |
| Pipe | a ring of the radius rule around the path at each of its fitted points, in the rotation-minimizing frame, mitred at kinks of the path; ends open, closed by a disc, or round: a disc of quads lifted onto a hemisphere (the rim of a half Quadball does not lie at equal angles, so it cannot continue the rings); the cage of a round end keeps its faces by the rule of section 6.3 |
| From Faces | a grid of samples on each four-sided Face or annulus, then Interpolate so that the limit points are the samples. Adjacent Faces share the vertices on their common Edge (section [From Faces: corners, sides and neighbours](#from-faces-corners-sides-and-neighbours)). Fails by cause: `FaceNotClosed`, `SideCollapses`, `CornersInLine`, `RimsFold`; a Face without sides is refused before, where the model is read |
| Import Mesh | faces by index; fails with `NotManifold` or `NotOrientable` naming the faces; orientation made consistent per component from its first face; optionally edges whose two faces do not share vertex indices in the file become creases after welding |

**The side of the plane to which a Sweep carries a profile** (signed off by the user on 2026-12-08). The rows of a Sweep carry a point q of the profile to X(s, q) at the arc length s of the path. A piece of the profile lies in a plane Π (a straight piece in the plane through it that the path crosses most squarely at its start, whose normal is the part of the tangent of the path across the piece); at the row s the plane is Π(s) with the unit normal n(s), the one the motion turns. The surface of the piece folds where its points do not all pass through the moving plane to the same side.

**Rule: the speed of a point through its plane is J(s, q) = n(s) · ∂X/∂s. The Sweep refuses the piece (`Cage.SweepFolds`) where J takes both signs over the points of the piece and the rows of the path, and where it lies within the tolerance of 0 for a point that does not move across its own curve. The tolerance is that of the profile times the rate ρ at which the motion turns and scales: J / ρ is a length, the distance of the point from the centre of the motion (for a profile across a path in a plane the distance from the centre of curvature, for a turn the distance from the axis). A piece all of whose points move through its plane to one side builds, forward or backward; one that moves only along its plane builds as a flat ribbon.** The decision is made on the exact motion, not on the rows of the cage, so that rows that step over a fold do not hide it. A piece in no plane (a curve in space) is not judged. Each piece of the profile is judged on its own.

**The motions it covers.** Every motion is X = P + S y with P(s) the point of the path, y = M(s)(q) − P(s) the offset of the carried point, y′ = ω × y with ω the rates at which the frame of the carriage turns, and S the similarity of the second rail (the identity without one):

| Rows | M | S | ρ |
|---|---|---|---|
| the path alone | the carriage: a translation along a line, the frame of its plane along a piece in a plane, the frame that does not turn about the tangent along a piece in space; a corner leaves what is carried as it is | I | \|ω\| |
| a closed path in space whose frame comes back turned about the tangent at its start by τ, in (−π, π] | the carriage with a twist of the constant rate −τ / L about the tangent, L the length of the path, so that the last row meets the first: every piece or part of it is a motion with that rate, and carries what the twist of the parts before it has turned | I | \|ω\| + \|τ\| / L |
| a second rail | one of the two above | σ R, the smallest rotation R that takes the offset m = M(s)(mark) − P of the carried marked point onto the offset d = W(s) − P of the rail point, scaled by σ = \|d\| / \|m\|, W(s) the point of the rail at the share s / L of its arc length | \|ω\| + \|ω_R\| + \|σ′ / σ\|, ω_R the rate of the turn of R (the twist's rate in ω) |

**Derivation.** Per length of the path X′ = P′ + S′ y + S y′ with P′ = T the tangent. The plane turns with R: its normal is S n_c / σ for the normal n_c the carriage carries. S = σ R is M x = [(m · d) x + k × x + (k · x) k / (|m| |d| + m · d)] / |m|² with k = m × d, so S′ follows from m′ = ω × m and d′ = W′ − T, W′ the unit tangent of the rail times the ratio of the lengths of the rail and of the path. So J = (S n_c / σ) · (T + S′ y + S (ω × y)), and the points of the plane move as a similarity: at the rate |σ′ / σ| scaled, at |ω_R| + |ω| turned, ρ their sum. Over a cell (a range of the parameter of a curve of the profile and a part of the path) the value and the derivative of each of P, y, m and W are enclosed on their own (the box of the path and of the rail, the axes of the frame over the part, the unit tangent of the rail over the part of its arc length), and the rules of differentiation by interval arithmetic (jets of ranges, one formula for numbers and for ranges, as in the guided loft) enclose S′ y + S y′, J, |ω_R| (the norm of the derivative of S / σ) and σ′ / σ. A closed path without a rail needs no more than that: its motion is that of the table with the rate of the twist added to ω.

**The rotation as a turn about a fixed axis.** The smallest rotation R takes m to d about k = m × d by the angle between them. Its matrix above divides by |m| |d| + m · d = |m| |d| (1 + cos α): where d lies against m the axis k is undefined, and in space the rotation jumps there, so that no enclosure of S′ over a cell that holds that place is bounded. Where m, d and their derivatives all lie in one plane across a unit vector n, R is the turn about n by the signed angle α with cos α = m · d / (|m| |d|) and sin α = n · (m × d) / (|m| |d|), and S x = [(m · d)(x − (n · x) n) + n · (m × d)(n × x) + |m| |d| (n · x) n] / |m|². That divides by |m|² alone: the angle passes π smoothly, so that S and S′, and their enclosures over a cell that holds the half turn, are bounded. Where both are defined they are the same matrix (k = (n · k) n, and |k|² / (|m| |d| + m · d) = |m| |d| − m · d), tested against each other: over numbers, over ranges (the turn about the axis lies within the rotation in space, and both hold every sample of the exact one), and through a half turn, where only the turn about the axis is bounded. The rows are built by the same rule ([`Transform::from_turn_between`] with the axis), so that a row whose marked point lies exactly against the rail point turns by the half turn about n, where without an axis the half turn is about an arbitrary perpendicular of the two.

The plane is certified by what the motion is made of, not read off the enclosures. The boxes of a range have width across any plane that no coordinate axis lies across, and the box of a tangent over a part of a curve, a cone, leaves its plane by the angle of the part (1.6 · 10⁻⁴ over a part of 7.7 · 10⁻⁴ of a circle), so that no enclosure lies in a plane within the tolerance. A motion lies in one plane Π, with the unit normal n, where the carriage is untwisted and turns about n alone, and the spine up to where the motion is run, every piece of the rail and the carried marked point lie in the plane through the point of the spine at the start of the motion across n, within the tolerance of the profile: the spine in a plane, the frame of the carriage about the normal of that plane (a rotation-minimizing frame is not), n the normal of the plane of the spine; a straight spine, whose frame does not turn, the plane of the first piece of the rail that lies in one (the rail all of straight pieces does not fix a plane, and the rotation in space holds). An object that lies in Π only within the tolerance is treated as in it, as everywhere in the kernel: the turn about n differs from the rotation in space by the tolerance over the length of m and of d, in angle. Elsewhere the rotation in space holds, and a cell where its divisor may be 0 is not clear. The guided loft takes the similarity of its ring from the same function ([`Jet3::similarity_onto`]) and passes no axis, so that its results are those of the rotation in space; its guides may pass one where its sections and guides lie in a plane, which no case needs yet.

**Cases.** J is decided per cell (a range of the parameter of a curve of the profile and a part of the path) against the tolerance times ρ: above it on the whole cell, the cell moves forward; below its negative, backward; a cell on which J is within it at one end and whose points move across their curve beyond it moves along the plane there and takes the side of the other end (a flat ribbon where that is the whole piece); every other cell is quartered, at most 12 times in both directions, and folds if it is not clear then. A piece with cells of both sides folds. A cell has no bound where |m|² or |d|² does not stay above 0 over it (the marked point or the rail point on the path), or where |m| |d| + m · d does not and the motion lies in no certified plane (the carried marked point against the rail point, where no smallest rotation in space takes it there, its axis swinging): it is not clear at any depth, and the sweep folds there.

| Case | Result |
|---|---|
| J above the tolerance everywhere, or below it everywhere | builds |
| J of both signs, or within the tolerance somewhere for a point that moves along its own curve | `Cage.SweepFolds` |
| every point moves along the plane across its curve | builds (flat ribbon) |
| the carried marked point against the rail point (a half turn of the rows), the whole sweep in one plane Π (the spine, the rail and the marked point within the tolerance of it, the carriage untwisted and turning about the normal of Π) | decided as any other rail: the turn about the normal of Π passes the half turn smoothly, and the rows turn by it |
| the rail point on the path, or against the carried marked point where the sweep lies in no such plane (its axis swings), at some place | `Cage.SweepFolds` (at a row itself, `Cage.RailDegenerate` where the point is on the path) |
| a closed path whose carriage does not come back with the tangent it started with | `Cage.PathUnsupported` |
| a closed path with a corner that the carriage does not turn at, whose frame comes back turned (the twist about the tangent of the path after the corner is no turn about the tangent at the start) | `Cage.PathUnsupported`; the Pipe, whose frame turns at the corners, closes |
| a piece that ends on the centre of the motion with a rail (the first-order enclosure does not tell J = 0 within the tolerance from a value past it before the halvings end) | `Cage.SweepFolds`; without a rail the enclosure is exact in the coordinate and the piece builds |

The tests: the carriage with a twist against the twist applied to the untwisted carriage, with the parts of the skew loop of 60° of holonomy (`chain_carriage_tests.rs`); the similarity as a turn about an axis against the rotation in space over numbers and over ranges, through a half turn, and unbounded where the vector may be 0 or the axis is not fixed (`jet.rs`); the turn between two directions about an axis, through the half turn (`transform.rs`); the decision on a pure scale, a scale that shrinks the points backwards or to rest, a rail that goes forward and then backward through the plane, a turn about the path against the twist that does the same, a rail that keeps the carried marked point where it is against no rail, a rail on the other side of the path, a rail in the plane of the path that takes the offsets through a half turn (backward by the turn about the normal, against the exact rows by central differences; folds as the rotation in space), the plane of the motion for every part of its certificate, and the enclosure of J against the speed of the exact rows by central differences (`rail_tests.rs`); the Sweep of a closed path with a twist that builds and one that folds, a rail that builds and one that folds, a rail through a half turn in the plane of the path that builds with the marked point on the rail, and rows exactly against the rail point that turn by the half turn about the normal (`sweep_tests.rs` of pm-subd).

**The disc of a ring of n faces** (signed off by the user on 2026-12-08). A Disc without a hole has n ≥ 3 vertices on its circle and every count is accepted: the number of faces around is not restricted to even numbers.

**Rule: the middle is a polygon of k vertices, k the largest even number not above n (k = 2 ⌊n / 2⌋) and at least 3, meshed as a grid of p × q quads with p + q = k / 2 and the sides differing by at most one. The first ring has one face on every edge of the circle: a quad over each edge of the outline of the middle, and for odd n one triangle on the one edge of the circle that is left over, whose apex is a vertex of the outline. Every further ring is n quads. The apex is a vertex on a line of symmetry of the grid, and the ring is turned so that the middle of the base of the triangle lies on the x axis, as does the middle of the right side of the grid for even n: the net of the disc has a mirror symmetry, and the disc is mirror-symmetric about the x axis for every n.**

| n | Middle | Apex of the triangle | Irregular vertices inside |
|---|---|---|---|
| 3 | one triangle (k = 3: no grid of p + q = 1 exists, and no edge is left over) | none | the 3 vertices of the triangle (valence 3) |
| even | p = ⌊n / 4⌋, q = n / 2 − p; the x axis runs through the middle of the right and the left side | none | the 4 corners of the grid (valence 3) |
| odd, n ≡ 1 (mod 4) | a square grid, p = q = ⌊n / 4⌋ | a corner of the grid (valence 4, a regular vertex); the line of symmetry of the net is the diagonal of the grid through it, which lies on the x axis | the 3 other corners |
| odd, n ≡ 3 (mod 4) | sides ⌊n / 4⌋ and ⌊n / 4⌋ + 1, the one with an even number of edges along y | the middle of the right side (valence 5); the line of symmetry of the net is the x axis | the 4 corners and the apex |

The triangle of an odd ring is a face that is not a quad: it converts to three cap cells around its face point (section 5.3). The vertices of the circle have two faces each (valence 3, regular boundary vertices) for every n. For even n the rule is the grid every even n had before odd counts were accepted, vertex for vertex (the same vertices and faces, in the same order). A Cylinder, Cone or Pipe takes the same phase for the rings of its tube as its caps have, so that the rim of a cap is a ring of the tube.

**The places of the vertices of a disc** (signed off by the user on 2026-12-08). The topology above says which vertices are joined; this rule says where they lie, so that the cage of a disc has no fold for any n and any number of rings.

**Rule: the cage of a Disc without a hole is the barycentric embedding of its net. The vertices of the outer ring lie on the circle of the cage radius R · 6 / (4 + 2 cos(2π / n)), at the angles of the ring (their limit points then lie on the circle of the radius R of the disc); every other vertex lies at the mean of its neighbours, the vertices it shares a side with. The nominal place of a vertex that is not on the outer ring is the limit point of that cage, and the nominal places of the outer ring lie on the circle of radius R.** The rule has no parameter: not a reach of the grid, not a share of the radius per ring, not a count.

Why this has no fold: a planar, 3-connected net whose outer face is a strictly convex polygon has, as its barycentric embedding, only strictly convex faces that lie counter-clockwise and overlap nowhere (Tutte's theorem, with positive weights, here all equal). The net of a disc is planar, every vertex has valence at least 3 (the vertices of the outer ring exactly 3), and it is 2-connected with any two of its faces, the outer ring included, sharing at most one side or one vertex, which makes it 3-connected; the outer ring is n ≥ 3 vertices on a circle, which is strictly convex. The tests check the strict convexity of every face on the nets of n = 3 … 40, 63, 64, 100 with 1, 2 and 5 rings and of every cage the primitives build (below). The embedding is the solution of a symmetric positive definite system, one row per vertex that is not on the outer ring, solved by conjugate gradients: O(vertices) per round, a number of rounds of the order of the width of the net. Measured with the whole tool (embedding, limit points and solve), n = 64 with 4 rings takes 43 ms against 36 ms for the layout before, and the largest disc, n = 256 with 256 rings (70 000 faces), 6.8 s against 4.0 s.

| Shape | Cage | Nominal places | What the solve does |
|---|---|---|---|
| Disc without a hole | the embedding | the limit points of the embedding, those of the disc on its own, and the outer ring on its circle | starts at the embedding, whose limit points are the nominal places: moves nothing but rounding |
| cap of a Cylinder or Cone, flat end of a Pipe (the rim is a crease) | the same | the same, since no stencil of a vertex of the disc reaches across a crease | the cap stays as it is; the tube is solved with its rim as before |
| round end of a Pipe (the rim is smooth with the tube) | starts at the embedding | the limit points of the embedding, lifted onto the hemisphere, the rim on the equator | solves the cap and the tube together; the cage leaves the embedding, and where the solve would turn a face over, the limit points give way as the rule of the faces of a round end below says |
| Disc with a hole | rings on circles in equal steps of the radius | the same places | solved from the nominal places; unchanged |

The vertices of the rim have the cage radius of the closed form and are at the same places as before (the turn named below apart), and the surface of a flat disc lies in its plane, so for a flat disc and the caps of a Cylinder and a Cone the surface is what it was, and only the places of the cage inside the rim differ: the vertices and faces and their order are those of the topology above. For the round end of a Pipe the nominal places differ, and so does the surface.

**Why not the places first.** The layout before this rule gave the vertices nominal places (the corners of the grid at half the radius, equal steps along each side, the rings in equal steps between the outline and the circle) and let the limit solve find the cage. The cage is the inverse of the limit map applied to those places, and the limit map is the lattice mask (1, 4, 1) ⊗ (1, 4, 1) / 36 only where the net is regular and its spacing does not change: at a corner of the grid (valence 3) and where the step of the grid changes into the step of the first ring the inverse overshoots, and it overshot enough to turn faces over. It was not a matter of small odd n alone: with 1 to 4 rings the cage folded for n = 3 (2 to 4 rings), 4 (3, 4), 5 (2 to 4), 6 (4), 7 (2 to 4), 11 (3, 4), 13 (4), 15 (4), 31 (1, 2, 4), 32 (1) and 64 (1 to 3); at n = 32 with one ring the corner of the grid lay at 3.3 and its diagonal neighbour at 4.5, from places at 5.0 and 3.75. No reach of the grid between 0.3 and 0.9 of the radius was free of folds for every count, so no value of the share was right; a reach as a function of n would be a rule with a threshold per count and still the inverse of the map. The embedding places the cage, not the limit points, and takes the limit points from it, so nothing has to be inverted.

**What this changes.** Every even count changes inside the rim, since the even counts fold too (above). The ring of a disc with n ≡ 1 (mod 4) faces around is turned by an eighth of a turn, because the axis of symmetry is the x axis for every count (it was the diagonal of the square grid). The nominal places of the round end of a Pipe differ from the equal steps of before: with the pipe of radius 10, 4 bands of 6.25 and caps of 1 to 4 rings, the largest distance of the surface of the end from its sphere changed as follows (millimetres; before the rule and after it):

| n | 1 ring | 2 rings | 3 rings | 4 rings |
|---|---|---|---|---|
| 3 | 1.225 → 1.210 | 2.166 → 1.444 | 2.479 → 1.746 | 2.581 → 1.088 |
| 4 | 1.118 → 0.475 | 2.118 → 0.820 | 2.451 → 0.796 | 2.559 → 0.620 |
| 5 | 1.074 → 0.724 | 2.144 → 0.553 | 2.474 → 0.070 | 2.579 → 0.683 |
| 6 | 1.217 → 0.549 | 0.322 → 0.474 | 0.486 → 0.406 | 0.540 → 0.339 |
| 7 | 1.485 → 0.484 | 0.351 → 0.398 | 0.535 → 0.046 | 0.600 → 0.412 |
| 8 | 0.717 → 0.267 | 0.042 → 0.282 | 0.118 → 0.256 | 0.130 → 0.207 |
| 9 | 0.774 → 0.342 | 0.216 → 0.257 | 0.222 → 0.031 | 0.197 → 0.263 |
| 10 | 1.042 → 0.317 | 0.091 → 0.213 | 0.130 → 0.178 | 0.147 → 0.131 |
| 11 | 1.026 → 0.295 | 0.171 → 0.184 | 0.196 → 0.024 | 0.183 → 0.174 |
| 12 | 0.875 → 0.160 | 0.117 → 0.126 | 0.088 → 0.120 | 0.117 → 0.081 |
| 16 | 0.889 → 0.082 | 0.092 → 0.050 | 0.024 → 0.061 | 0.031 → 0.029 |
| 31 | 1.049 → 0.065 | 0.155 → 0.023 | 0.055 → 0.042 | 0.041 → 0.019 |
| 32 | 0.954 → 0.034 | 0.132 → 0.024 | 0.036 → 0.021 | 0.026 → 0.019 |

Of the 52 combinations the deviation fell by more than a tenth in 36, rose by more than a tenth in 11 (the largest: n = 8 with 2 rings, 0.042 → 0.282; n = 16 with 3 rings, 0.024 → 0.061) and stayed within a tenth in 5. The embedding puts the rings of a small ring of vertices at radii that grow geometrically (the faces of a ring are about as wide as they are long), where the equal steps sampled the hemisphere evenly; where a count had a good value by the equal steps, it has a worse one now. Of the 52 combinations 19 had a cage of the round end that folded before the rule (n = 3, 5 and 7 with 3 or 4 rings; 6, 9, 13 and 15 with 4; 11 with 3 or 4; 31 with 1, 2 and 4; 32 with 1; 64 with 1 to 3); now 4 do, those of n = 64.

**Why this rule.** The alternatives were measured on the flat disc with 1 and 2 rings, radius 10, and as the round end of a Pipe (the same layout lifted onto the hemisphere; the deviation is the largest distance of the surface from the sphere over a grid of 9 × 9 points per Face, in millimetres). The surface of a flat disc lies in its plane for every alternative to within the linear resolution, and its boundary deviates from the circle by the spline of the ring, which depends on n only, so neither tells them apart; what differs is the irregular vertices, the faces that are not quads, whether the cage folds, and the deviation on the hemisphere.

| n, 2 rings | Rule | Apex always a corner | Centre as one n-gon | Fan to a centre vertex | Pentagon on the odd edge |
|---|---|---|---|---|---|
| 3 | 3 irr., max valence 4, hemisphere 1.44 | the same | the same | 1 irr. (valence 3), no fold, 1.33 | the same as Rule |
| 5 | 3 irr., 4, 0.553 | the same | 5 irr., 4, 2.13 | 1 irr. (valence 5), 0.21 | 5 irr., folds, 2.16 |
| 7 | 5 irr., 5, 0.398 | 3 irr., 4, 0.467, not symmetric | 7 irr., 4, 2.07 | 1 irr. (valence 7), 0.140 | 5 irr., folds, 0.375 |
| 9 | 3 irr., 4, 0.257 | the same | 9 irr., 4, 2.03 | 1 irr. (valence 9), 0.195 | 5 irr., 0.211 |
| 11 | 5 irr., 5, 0.184 | 3 irr., 4, 0.161, not symmetric | | 1 irr. (valence 11), 0.247 | |
| 16 | 4 irr., 4, 0.050 | | 16 irr., 4, 1.96 | 1 irr. (valence 16), 0.330 | |

"irr." counts the vertices inside the disc whose valence is not 4. The even neighbours under the same rule have hemisphere deviations of 2.16 (n = 4), 0.346 (6), 0.139 (8), 0.156 (10) and 0.110 (12), so the rule for odd n lies where the even rule does for n from 9 on; below that, every layout of this kind is poor on the hemisphere, the fan least so. The fan has a better hemisphere deviation than the rule up to n = 9 and a worse one from n = 11, and its centre has the valence n, which is why it was not taken: the surface at a vertex of high valence is the cap of 5.4, whose curvature degrades with n (open point 1 of section 13). The centre as one n-gon has n irregular vertices and a face point of valence n. The pentagon makes, with one ring, a boundary vertex with a single face, a corner of the boundary: the boundary then deviates from the circle by 0.87 at n = 5 instead of 0.094; and it can be symmetric only where a side of the grid has an odd number of edges, which a grid of two even sides does not have. Always putting the apex at a corner is not symmetric where the grid is not square, and for the grids that are square it is the rule.

**Where the rule is weak.** The disc has irregular vertices (the corners of the grid, the apex) whose surface is the cap of 5.4, and for small n every layout of this kind is poor on the hemisphere (the table above); the cage of a flat disc has no fold for any n (the rule above).

**The faces of a round end** (signed off by the user on 2026-12-08). The cap and the tube of a round end are solved together with a smooth rim, so the limit points of the vertices next to the rim are those of a cubic spline across it, and the cage is the inverse of that map. Along a line of the net the cage spacings d and the spacings h of the nominal places satisfy (d₋₁ + 4 d₀ + d₁) / 6 = h₀, and the inverse of that tridiagonal system has the kernel (−(2 − √3))^|k|, which alternates in sign. A spacing h that rises by more than a factor of 3 + √3 ≈ 4.73 from one interval to the next (the band of the tube against the ring of the end) therefore makes a spacing d negative: the faces over that interval are turned over, though the surface is smooth. Measured on a pipe of radius 10 and length 25, as the ratio of the band to the arc from the equator to the next ring: no face of the cage turns over at the ratios up to 3.4, some do between 3.5 and 4.7 (the faces of the net bring the fold in somewhat earlier than the one-dimensional bound), and every pipe has them from 4.6 on. The ratio is about the aspect of a band, 2π R / n against its length, over 1.5, so it exceeds 4 for n = 64 already with 4 bands, and is above 20 with 1. No layout of the places of the cage vertices can help while the rows of the tube stay on their path points, since for a band of 25 and an arc of 1.5 (n = 32, 1 band) there is no cage with every spacing positive that has those limit points at all.

**Rule: where the cage that puts every limit point on its nominal place has a face that turns over, the limit points are those nearest to their nominal places in least squares among the cages whose every face satisfies the linear constraints below; where no face turns over, the cage is that of the nominal places, unchanged.** A face turns over where the area of its cage polygon along the side of its nominal polygon (the direction of its area vector) is at most the linear resolution times its perimeter (the convention of the face normal of a cage). The constraints, for a face whose nominal polygon has a side and is star-shaped about the mean of its corners: let r_i be the vectors from the mean of the corners of the cage face to its corners and ρ_i those of the nominal polygon, both in the plane across the side N, u_i the unit vector of ρ_i, θ_i the angle from ρ_i to ρ_(i+1), and α_i = ½ · (9/10) · the least of min (θ, π − θ) of the two fans at corner i. For every corner: r_i · u_i ≥ ½ |ρ_i|, and r_i lies within the angle α_i of u_i, as the two half planes r_i · (tan α_i · u_i − N × u_i) ≥ 0 and r_i · (tan α_i · u_i + N × u_i) ≥ 0. Every constraint is linear in the positions (the mean is), so the program is convex: least squares under linear inequalities, solved by the method of multipliers with Newton steps and conjugate gradients (`ConstrainedLeastSquares` in `pm-numerics`). It has a solution, since the nominal places as positions meet every constraint with room.

**Why the constraints keep every face.** The area of a polygon along N is the sum over its sides of the area of the triangle from any point to the side, ½ N · (r_i × r_(i+1)), and the mean of the corners is such a point; the part of a corner along N changes none of these. A triangle has a positive area when the angle from r_i to r_(i+1) lies in (0, π). That angle is θ_i + φ_(i+1) − φ_i, with φ_i the angle from ρ_i to r_i (r_i · u_i is above 0, so φ_i is defined and below a right angle). The constraints give |φ_i| ≤ α_i, so the angle is at least θ_i − α_i − α_(i+1) and at most θ_i + α_i + α_(i+1); each α is at most 9/20 of the room min (θ, π − θ) of both fans at its corner, so α_i + α_(i+1) ≤ 9/10 of the room of fan i, and the angle lies in [θ_i − 9/10 room_i, θ_i + 9/10 room_i] ⊂ (0, π) (room_i ≤ θ_i and ≤ π − θ_i). So every fan triangle has a positive area, and so has the face. The proof needs θ_i in (0, π) for all i, that is, the nominal polygon star-shaped about its mean: for a face without that (or without a side) there are no constraints, and it does not decide whether the unconstrained cage is solved again. The shares are the choice of how much of what the proof allows is used: the whole of it (a share of 1) leaves a face with no area at the boundary; 9/10 leaves each fan triangle a tenth of the least of its nominal angle and its supplement, and ½ of the nominal distance keeps a triangle from collapsing onto the mean. The tests check the implication on random polygons of 3 to 8 corners: none of the polygons that satisfy the constraints has an area at most 0, and many that do not satisfy them have.

| Case | Constraints | Result |
|---|---|---|
| no face of the cage of the nominal places turns over (every flat disc, cap, flat end of a Pipe, every round end whose bands are not far wider than the rings) | none | that cage, bit for bit |
| some face of it turns over (the ratio above) | those of every face with a nominal polygon that has a side and is star-shaped about its mean | the minimum of the squared misses of the limit points under them; the limit points of the vertices around the rim leave their places, those far from it stay near theirs |
| a face with a nominal polygon that has no side or is not star-shaped | none | not part of the decision and not constrained |
| a corner of a face that is not solved for (a vertex that stays) | its position enters as a constant | |
| the program does not settle, or a face still turns over | | `Unreachable`, raised as a bug of the shape by the blueprint |

Measured with the pipe of radius 10 and length 25 for n = 3 … 16, 31, 32 and 64, 1 to 4 bands and 1 to 4 rings (272 pipes): no face of any round end turns over (the cage of the nominal places turned over a face in 20 of the 68 pairs of faces around and bands: 1 band at n = 6, 7 and from 9 on, 2 bands from n = 31, 3 bands at 31, 32 and 64, 4 bands at 64). The largest distance of the surface from the nominal shape (7 × 7 points per Face, millimetres; the cage of the nominal places that turns faces over, and the cage under the constraints) for the pairs that turned over:

| bands, n | 1 ring | 2 rings | 3 rings | 4 rings |
|---|---|---|---|---|
| 1, 6 | 0.889 → 0.958 | 0.546 → 0.546 | 0.534 → 0.534 | 0.532 → 0.532 |
| 1, 7 | 1.088 → 1.304 | 0.470 → 0.470 | 0.452 → 0.452 | 0.449 → 0.449 |
| 1, 10 | 0.606 → 0.464 | 0.331 → 0.470 | 0.543 → 0.462 | 0.281 → 0.462 |
| 1, 16 | 0.611 → 0.468 | 0.309 → 0.420 | 0.579 → 0.413 | 0.254 → 0.412 |
| 1, 31 | 0.796 → 0.718 | 0.546 → 0.510 | 0.468 → 0.317 | 0.407 → 0.450 |
| 1, 32 | 0.556 → 0.440 | 0.234 → 0.597 | 0.527 → 0.413 | 0.194 → 0.459 |
| 1, 64 | 0.475 → 0.386 | 0.205 → 0.476 | 0.456 → 0.283 | 0.138 → 0.365 |
| 2, 31 | 0.177 → 0.195 | 0.077 → 0.084 | 0.068 → 0.053 | 0.077 → 0.083 |
| 2, 32 | 0.107 → 0.124 | 0.096 → 0.114 | 0.065 → 0.049 | 0.104 → 0.106 |
| 2, 64 | 0.098 → 0.110 | 0.079 → 0.140 | 0.046 → 0.049 | 0.091 → 0.101 |
| 3, 64 | 0.054 → 0.057 | 0.053 → 0.051 | 0.020 → 0.027 | 0.016 → 0.019 |
| 4, 64 | 0.030 → 0.032 | 0.022 → 0.021 | 0.010 → 0.018 | 0.017 → 0.017 |

The deviation is of the order it was (the surface between the limit points is what it is); the cage that turned faces over had its limit points on the sphere and a surface that is a spline through them, and the cage under the constraints has limit points off the sphere by up to about a millimetre near the rim and a surface that stays as near. The cost is the program of the faces: for the whole pipe (both ends) 5 to 8 ms at n = 16, 26 to 79 ms at n = 32 and 51 to 128 ms at n = 31 (1 band, 1 to 4 rings), 167 to 507 ms at n = 64 (1 band), about 100 to 250 ms per end at n = 64; where no face turns over the cost is that of the unconstrained solve.

**Why this rule.** The constraint that every face keeps its side exactly (its area above the margin) is not convex (the area of a face is a quadratic form with two positive and two negative eigenvalues), and its program was built and measured: sequential linearization diverged at n = 31; with a convex part of the second derivative it converged at a linear rate of about 0.9 per round, 20 to 70 s at n = 31; the method of multipliers on the non-linear constraint crawled along curved valleys, and with trust regions and the exact second derivative the multipliers oscillated between two minima. The linear constraint that every edge of the cage keeps the direction of the edge between its targets is convex and cheap but does not imply the faces (a quad whose edges each turn by less than a right angle can be reversed), and left folds at n = 6, 31, 32 and 64. The embedding of the net of the end and the first bands of the tube in the plane gives faces that are conformally square, so the arc between rings is about the width of a face whichever lift onto the hemisphere is taken, and it leaves the ratio above. The cones are the convex family that implies the faces; they reach less than the exact constraint does, so the limit points give way somewhat more than they have to.

**Topology.**

| Operation | Rule | Errors |
|---|---|---|
| Extrude (faces) | the boundary vertices of the region are duplicated; the region moves to the copies; a quad per boundary edge of the region joins old and new. As a region or per face. Positions: along the mean normal of the region faces at each vertex, or along a direction, by the distance | |
| Extrude (boundary edges) | a new vertex per vertex of the chain, a quad per edge | `NotBoundary` |
| Inset | as Extrude, the copies moved into their faces by the distance instead of out of them | `InsetTooLarge` where copies would cross |
| Insert Loop | every quad of the ring is split between its two ring edges; the new vertices lie at the ratio on each ring edge, counted from the side of the first vertex of the picked edge, carried consistently along the ring; n loops at i / (n + 1) or at even distance from the given ratio | `NoRing` for an edge without quads |
| Offset Edges | for each chosen edge and each chosen face beside it (both, or the faces named), the face is split parallel to the edge: the new line runs through the points at the ratio on the two sides of the face next to the edge; lines of neighbouring chosen sides of one face meet; where a chain ends inside the surface the next face gets the end of the split as an extra vertex and has five sides | `OffsetFace` where every side of a face is chosen, `OffsetTooLarge` from a ratio of one half |
| Insert Point | each point is a vertex or becomes one on its edge at its ratio; consecutive points must lie on one face, which is split between them | `NoCommonFace`, `SameEdge` |
| Slice | a vertex within the linear resolution of the plane is on it; an edge with ends on both sides gets a vertex where it crosses; a face with on-plane vertices that are not neighbours is split between them, pairwise in the order of its boundary; with Keep one side the faces strictly on the other side are deleted | |
| Subdivide | Simple: each chosen face is replaced by the quads of one refinement step with face point and edge points at the plain averages and the vertices kept; faces beside the selection get the edge points as vertices. Exact: whole components only, one step of section 5.1 including the tags; the surface is unchanged | `ExactNeedsComponent` |
| Bevel | per corner (face, vertex) at an end of a chosen edge a new vertex: on the unchosen edge of the face at the distance if one edge of the face there is chosen, on the bisector at the distance from both if both are, the old vertex if none is. Faces take their new corners; each chosen edge becomes a quad between its four new vertices, split along into the segments; each vertex with chosen edges becomes a face over its new vertices if there are three or more. Two corners that ask for a point on the same unchosen edge share one vertex. The strip is flat across | `BevelTooLarge`, `BevelBoundary` for a boundary edge |
| Bridge | two boundary chains with the same number of vertices, both loops or both open; faces as sets are removed first and their boundary loops taken. Loops are paired starting at the nearest pair of vertices, shifted by the twist, in the directions that keep the orientation; rows of quads between, the segments at equal fractions | `BridgeCounts`, `BridgeKinds` |
| Fill Hole | One face: the loop as a face. Fan: a vertex at the centroid, a triangle per edge. Grid: a loop of 2 (a + b) vertices as a × b quads, a and the starting corner given, inner vertices by bilinear blending of the four sides | `NotALoop`, `GridCount` |
| Weld | the vertices become one at the first, the last or the centre; degenerate leftovers are removed | `NotManifold` |
| Weld by distance | vertices closer than the distance are grouped (transitively) and each group welded at its centre | `NotManifold` |
| Stitch | two boundary chains with the same number of vertices, each listed in the direction of its own boundary; the first of one is paired with the last of the other and so on, each pair welded | `StitchCounts`, `NotManifold` |
| Unweld | each chosen inner edge becomes two boundary edges; a vertex whose fan the chosen edges separate is split. A single edge with both ends inside the surface cannot open (its two lips would join the same two vertices) | `NotInner`, `NotSeparated` |
| Delete | faces are removed; an edge or vertex removes the faces around it; vertices are split where fans separate; elements without faces go | |
| Dissolve | an edge: its two faces become one; a vertex: all faces around it become one. A face that would visit a vertex twice is refused | `WouldPinch` |
| Collapse | each edge is welded at its middle | `NotManifold` |
| Spin Edge | the edge is removed and inserted again between the next vertices around the joined face, counter-clockwise | `NotInner` |
| Duplicate | copies of the faces with new vertices, moved by the motion | |
| Detach | Unweld along the boundary of the region | |
| Thicken | a copy of the component with every vertex at its position plus the distance along its limit normal (at a corner frame: the mean of the normals of its sectors); a quad per boundary edge between original and copy unless "without sides", the rim edges of both sheets then creased; of the two sheets the one farther along the normals faces as the original and the other is reversed, so that the closed result faces outward for either sign of the distance; without sides the copy faces as its original; both sides: half the distance each way | `NoNormal` at a vertex where the surface has no direction |
| Flip | every face of the component reversed | |

**Shape.** A motion is a rigid motion or a scaling about a pivot along the axes of the chosen space.

| Operation | Rule |
|---|---|
| Transform | the vertices of the selection are moved by the motion. With soft selection every other vertex within reach follows by the motion scaled by its weight (a translation by the weight, a rotation by the weighted angle, a scale by 1 + weight · (factor − 1)); reach is a length along cage edges from the nearest selected vertex (shortest paths) or a number n of rings, of which ring n + 1 is the first that stays; the weight falls with the fraction d of the reach as 1 − d (Linear), 1 − 3 d² + 2 d³ (Smooth) or √(1 − d²) (Bulge) |
| Slide | an edge chain: each of its vertices moves along the edge that crosses the chain there, to one side for a positive ratio and to the other for a negative one, by the ratio of that edge. A vertex: along a named edge by the ratio |
| Smooth | steps times: each chosen vertex moves by the strength toward the average of its neighbours along edges; a vertex on a crease or boundary uses its two neighbours on it; corners stay |
| Flatten | onto the plane, along its normal; best fit: through the centroid, normal to the direction of least variance |
| Straighten | onto the line; best fit: through the centroid along the direction of greatest variance |
| Circularize | the best-fit plane and centre of the loop, the mean radius or the given one, the vertices at equal angles in the order of the loop, starting at the angle of the first |
| Set Position | the chosen coordinates of each vertex set to the value, or to the mean of the selection |
| Pull | Cage: each vertex to its nearest point on the targets plus the offset along their normal. Limit: the positions for which the limit points lie there: the targets are the nearest points to the present limit points, the positions follow by the limit solve below, and both are repeated until no target moves by more than the linear resolution. A vertex the targets give no point for fails the tool with `NoTarget` |
| Match | G0: the chain is fitted to the target Curve (section 6.3, chain fitted to a Curve) between the points of the target nearest to its ends; the largest distance of the fitted boundary from the target is returned with the outcome (for a circle of radius 10 it is 6 · 10⁻⁴ with 16 faces and falls sixteenfold per doubling). A closed chain needs a closed target without kinks. G1 in addition: the next row of vertices inward is moved along the normals of the Face beside the target so that the derivative of the surface across the boundary lies in that Face's tangent plane at each fitted point (a tridiagonal system in the amounts). Associative: the match is stored in the feature and applied again when the feature regenerates |
| Interpolate | the positions for which the limit points of the chosen vertices are their present positions, all others fixed: the limit solve below, once |
| Mirror | positions reflected, faces reversed |

**The limit solve.** For a fixed cage topology the limit points are a fixed linear map of the positions. **Rule: the positions of the chosen vertices are those that bring their limit points nearest to their targets in least squares, all other vertices fixed; among several such positions, those nearest to the present ones.** It is solved by conjugate gradients on the normal equations, started at the present positions. If a limit point then misses its target by more than the linear resolution, the targets cannot be reached with these vertices (the alternating displacement of the eight corners of a cube changes no limit point), and the tool fails with `Unreachable` naming the vertex that misses most. Interpolate, Pull, the round primitives and From Faces use this one solve. The simpler iteration p ← p + (target − limit point) is not used: it contracts on a regular grid (by 8/9 per round) but stalls around a face of many sides, whose limit map has eigenvalues near zero.

**Tags.** Crease, Uncrease, Sharpness set `Sharpness` on edges; on vertices Crease sets and Uncrease clears `corner`. Freeze and Unfreeze set `frozen`.

**Errors.** `CageError` is one enum; every variant carries the handles of the elements it concerns and no text.

### 6.4 Symmetry

**Rule: a symmetric component is stored as its fundamental domain and its group; the whole component is the union of the images of the domain. Establishing the symmetry and keeping it after every operation are the same construction, the fold.**

```rust
pub struct Symmetry { component: u32 /* number of the smallest face of the component */, kind: SymmetryKind }
pub enum SymmetryKind {
    Mirror { planes: Vec<Plane> },                  // one to three, mutually perpendicular, normals pointing into the domain
    Radial { axis: Frame, count: u32 },             // z axis: the axis; x axis: along the first bounding half-plane
}
```

- **Domain.** Mirror: the side of every plane its normal points to. Radial: the wedge from the first half-plane to its turn by 2π / count, counter-clockwise about the axis.
- **Name.** A component is named by the number of its face with the smallest number. Numbers are never reused; the fold gives every component it returns the number of its own smallest face, so deleting that face, splitting the component or joining two leaves every symmetric component named. Components with different symmetries that an operation joins fail with `SymmetryConflict`.
- **Fold.** Slice the component at each bounding plane (section 6.3), delete what lies outside the domain, and put every vertex within the linear resolution of a bounding plane or of the axis exactly onto it. A face with a corner strictly outside after the cuts is deleted, and so is a face that is an image of a face of the domain or of itself: for Mirror a face that lies in a bounding plane (it is its own image), for Radial a face that lies in the second half-plane (it is the turn of a face in the first). The faces that lie in the first half-plane stay.
- **Expand.** The domain and its images under every element of the group, welded where they share a vertex on a bounding plane. Each element of the expanded cage knows its source in the domain and the group element, its image, that maps the source to it; where several group elements give one element (a vertex on a mirror plane is its own image under the reflection at it) the image is the smallest. An element is addressed by its source handle and its image; `Cage::apply_images` takes besides the operation a list, parallel to the elements it names, with the image of each, and `Cage::apply` is the case of all images 0.
- **The two copies of a radial seam vertex are one vertex.** A vertex on the first half-plane and its partner on the second (the vertex nearest the turn of the first, within the linear resolution) are the two stored copies of one vertex of the whole cage. Both stay on their half-planes when an operation moves them (the move is projected into the half-plane: distance from the axis and position along it change, the angle does not); the copy on the first half-plane decides where both lie, and if only the copy on the second moved, the first is placed at its turn back; the second is always the exact turn of the first. Tags that live on a vertex (corner, frozen) are the same on both. A vertex on the axis lies on both half-planes and is one vertex. Radial Symmetry fails with `SymmetryBroken` when it is established on a cage whose half-planes do not pair; an operation that removes the faces beside one copy leaves the other an ordinary vertex on its half-plane.
- **Operations: what an operation moves, it moves in the domain, and the images follow from the fold.** Every operation has one of four classes (`CageOp::symmetry_class`).
  - *Moves only* (Transform, Slide, Smooth, Flatten, Straighten, Circularize, Set Position): runs on the domain alone, with its elements and geometry carried into the frame of the first element it names (see below). A vertex on a bounding plane or on the axis keeps its place on it, so a displacement along the normal of a plane is dropped.
  - *Builds and moves* (Duplicate with its motion; Extrude of faces and of edges along a fixed direction by a distance): runs in two parts, which the operation exposes (`parts`). The building part (the same operation with the displacement taken out: distance 0, the motion of a translation by zero) runs on the expanded cage, so its result is symmetric and nothing crosses a plane, and is folded; the moving part is a Transform of the vertices of what the building part left selected, by the displacement, run on the domain as a move of the first class. Without symmetry the operation runs as one and gives the same cage as the two parts one after the other.
  - *Carried* (every other operation): runs on the expanded cage with its elements and geometry carried into the frame of the first element it names. It displaces nothing by a parameter, so no image can enter the domain: what it builds or moves follows from the faces and edges it works on and from distances measured in them (Extrude along the normals or out of the surface, Inset, Offset Edges, Bevel, Bridge, Fill Hole, Subdivide, Insert Loop, Insert Point), or from the vertices it names (Weld, Stitch, Collapse), or it moves nothing (Delete, Dissolve, Unweld, Detach, Flip, Spin Edge, the tags), or the caller places what it adds (the points of Face), or it cuts and deletes without moving a vertex (Slice, which acts on every face and so on the symmetric components as well), or it adds a component of its own (Box, Plane, Import Mesh). The symmetry tools run on the component themselves.
  - *Refused* (Mirror of a component that has a symmetry): it moves the whole component in place, so the domain would leave its fundamental domain; it fails with `SymmetricComponent`, and the symmetry is cleared first.
- **Carrying.** The operation is carried into the frame of the first element it names: if that is the image g of its source, every element it names that lies in the same symmetric component is replaced by the element whose image is g⁻¹ times its own, and every geometric parameter is mapped by g⁻¹. Points, vectors, directions, planes, lines, frames and motions are geometry; lengths, distances, ratios, counts, sharpnesses are not. The angle of a rotation, the ratio of a slide along a chain (to the left for a positive one) and a position counted from the first end of an edge are senses: a reflection reverses the first two, and the first end of the carried edge may be the other end of its source. A parameter that cannot be carried (a coordinate of Set Position under a turn that maps no axis to an axis; the grid of a Fill Hole under a reflection) fails with `NotMappable`. Then, for a carried operation, the elements it works on as a set (each element alone) are replaced by all images of their sources, so that a selection that reaches across a bounding plane (a region extruded across it) is one operation on one cage, with no seam. Elements that are a structure (a chain, a loop, the vertices of a weld, the edge of an Insert Loop) stay the elements they are.
- **Exactness on a plane.** A vertex within the linear resolution of a bounding plane is put onto it by one projection; "exactly on it" in the invariant means within 16 units of the last place of the larger coordinate, because a distance computed from coordinates is no more exact. For planes along the axes of the world through the origin the projection is bit for bit exact.
- **Invariant 7** (section 4.3), checked by `Cage::check`: the anchor face exists and no component has two symmetries; every vertex lies inside the domain; those within the linear resolution of a bounding plane or of the axis lie exactly on it; no face is an image of a face of the domain or of itself; the two copies of a radial seam vertex are at the exact turn of each other and agree in their corner and frozen tags; the expanded cage is a valid cage (an edge on a bounding plane with two faces of the domain, or a valence above the limit after welding, is `SymmetryNotExpandable`).
- **Numbers.** The images and what an operation makes on the expanded cage are numbered anew after the fold, from the counters of the cage the operation started from, so that the numbers are those of the operation on the domain alone.
- **Names.** An element of the expanded cage that is the image of a source under the group element number g ≥ 1 is named as the copies of a pattern are: `Copy` of the source with the instance g as a second source.
- **Conversion.** The surface is that of the expanded cage; nothing in section 5 knows symmetry. The Faces of an image are named as the copies of a pattern are: the name of the source with the instance g.
- **Moving a cage.** `Cage::moved` moves every vertex by a similarity and carries the symmetries along: the planes and the axis are the images (a reflection reverses the axis of a radial symmetry, since it reverses the sense of a turn), a vertex on a plane, the axis or the first half-plane is put exactly onto it again, and the second copy of a seam vertex is the exact turn of its partner. The feature uses it for the copies of patterns and mirrors.
- Mirror Symmetry and Radial Symmetry fold the component and store the group; a component that has a symmetry is expanded first, so whether the other side existed before does not matter. Clear Symmetry replaces the component by its expanded cage.

| Case | Result |
|---|---|
| a vertex dragged across a mirror plane | the faces it drags across are cut at the plane and what is beyond is deleted |
| a vertex on a mirror plane dragged off it | it slides along the plane |
| the seam edges dissolved | the fold cuts the faces that now straddle the plane: the seam returns |
| a face straddling the plane when symmetry is established | cut at the plane |
| a region extruded across a plane along a fixed direction oblique to it | one extrusion without a wall along the seam; the vertices on the plane move along it, and the images follow |
| a vertex on the axis of a radial symmetry | lies on both half-planes, is placed on the axis, and is one vertex of the expanded cage |
| one copy of a radial seam vertex moved | both stay on their half-planes and are the exact turn of each other |
| the faces beside one copy of a radial seam vertex deleted | the other copy is an ordinary vertex on its half-plane |

### 6.5 Selection queries

Loops, rings, growing, shrinking, the path between two elements (fewest edges, ties by the smaller numbers), linked components and the sets of Select Similar are queries on `CageTopology`: `Cage::select(query) → Elements`. The UI never walks the cage. The answer is a set of elements in the order of their numbers, not a walk: the chain a tool needs in order (Circularize, Slide, Stitch, Match) is the order in which the user selected its vertices, and a loop taken by the query Loop gives its vertices to a tool that takes a set (Weld, Flatten, Smooth).

### 6.6 Geometry from other features

`pm-subd` sees the rest of the model through values and one trait:

```rust
pub trait GeometrySource {
    /// The point of the targets nearest to `point`, and the normal of the target there.
    fn nearest(&self, point: Vec3) -> Option<(Vec3, Vec3)>;
}
```

- **Curves** (profiles, paths, sections, the target of Match) arrive as `Curve` with a range and a direction, resolved by the feature layer from references to curves of sketches, Edges and pieces of either, with the kinds meowNURBS accepts. Any kind of Curve works: the fit only evaluates points, tangents and arc length.
- **Faces** (From Faces) arrive as `Surface` with four sides or two closed rims in the parameter plane.
- **Pull targets** arrive as a `GeometrySource` the session builds over the certified distance of `pm-analysis` on the chosen Faces and Bodies.
- **The normal of the Face beside a Match target** arrives as a function of the parameter of the target Curve.

An operation of the open mode that uses such geometry stores positions only: the cage does not remember the target. The exception is an associative Match, which the feature stores as a reference with the numbers of the chain (section 8.1).

### From Faces: corners, sides and neighbours

**Principle.** What a user sees as a side is a side, whatever number of Edges it has. The Loop decides once, by how far it turns at each Vertex; whoever fits a cage or a net afterwards takes the sides as they are and does not ask again.

The rule (`pm_geometry::square_corners`, applied by `FaceAlgorithmsFaceRef::sides`), with the turn measured between the tangents of the two Edges in space:

| Joints of the Loop that turn by more than 5° (`WIDE_KINK`) | Sides |
| --- | --- |
| four | cut there |
| more than four, but each beside the four that turn most turns by at most a quarter (`SIDE_KINK_SHARE`) of the least of the four | cut at the four that turn most |
| fewer than four, but the Loop turns at exactly four Vertices in all (more than their tolerance explains) | cut at these four, however slight two of them are |
| otherwise | none: refused with the number of corners, the joints above 5° |

5° is the kink over which a blend reads a chain of Edges as going on (`WIDE_KINK`). The third row is the Face that can be cut nowhere else, e.g. a patch of four Edges that runs out almost tangentially at two of its corners; Freeform lays its net the same way, so its edits stay where they are. The share keeps a rectangle with a slight bend in one side four-sided (up to 22.5° beside right angles) and a rectangle with a corner cut off (two turns of 45°) five-cornered. The turns do not depend on where the Loop starts, so neither do the corners.

Nothing jumps at the 5°. The corners are always the joints that turn most, so a joint that comes to turn a little more than the bound decides at most whether a Face is taken, never where it is cut. Below the bound and above it the cage would round a kink alike, by an amount in proportion to the angle.

Joints within a side or a rim are not judged by a tolerance: a kink between the Edges, or between their curves on the Surface, is rounded by the cage, whose boundary passes through the samples of the side. Between two samples it leaves the Edge there by up to 0.9 % of their distance for a kink of 3°, 1.5 % for 5° and 6.5 % for 22.5°; more cage Faces make it less. A rim has the bound of 5° alone: its columns belong to the other rim as well, so none of them can be laid on a corner. Gaps are judged by the tolerance of the boundary, the largest of the Edges and Vertices of the Face: two pieces that meet lie within it of one Vertex, so within twice it of each other.

**Neighbours.** Two sides of different Faces are one if their samples lie within the sum of the tolerances of the two boundaries of each other. The two counts belong to the first Face; each neighbour takes them exchanged where its common side runs along the other direction of its grid, so a common side always has one count in a row or a block of Faces. Where three Faces meet round a corner and the counts differ, one of the common sides can ask for both counts; the Face then follows its first neighbour, and the other side stays open. Equal counts always close.

| The Face | What the user is told |
| --- | --- |
| one Loop without four clear corners | `Subd.FaceCorners`, with their number |
| two trims, a corner on one of them | `Subd.FaceRimCorners`, with their number |
| three Loops or more | `Subd.FaceLoops`, with their number |
| closed round the Surface, a ring of several Edges | `Subd.FaceRings` |
| sides that leave a gap, a side at a pole, four corners in one line, rims with no band between them | `Cage.FaceNotClosed`, `Cage.SideCollapses`, `Cage.CornersInLine`, `Cage.RimsFold` |

Each names the Face, and the page lights it up. The errors of the cage carry a position in the list the operation takes; the session, which knows the operation, turns it into the objects (`ModelRefs::chosen_at`). The sections of a Loft use the same way.

**Three, five and more corners are refused, for now.** A Face with n corners could carry a cage of n patches round a middle vertex. That needs one count for all sides instead of two, an even one, so that each side is cut at its middle, and the neighbours would have to take it over. It is a tool of its own to design, not a case of this one; until then a Split Line through the Face gives parts with four corners.

### From Faces on a sheet with a hole

Keep both boundaries of an annulus. A closed row of the cage follows each rim, with no duplicated column at the join. The first count specifies faces per quarter of the circumference, so the default of four produces sixteen columns. The limit per direction applies to the whole circumference. The second count specifies faces across the band.

| Boundary | Grid |
| --- | --- |
| Four chains meeting at corners | Interpolate the four sides in the parameter plane. |
| Two winding rings of one Lane each | Open the tube between the rings and use the four sides of the resulting patch. |
| Two non-winding closed Loops without a corner | Match the rims cyclically and build a periodic grid. |
| Rims with a gap or a corner, no consistent orientation, or other boundary structure | Refuse the fit before changing the cage. |

Sample each rim at equal fractions of its arc length in space. Traverse the second rim in reverse. For each cyclic shift, check the sign of the bilinear Jacobian at the four corners of every cell between the sampled rims. A zero or change of sign rules out the shift, since the determinant is affine on each cell. Choose the shortest total length of the straight segments between paired samples, keeping the smaller shift on a tie within the sum of the linear resolutions. Interpolate each pair in the parameter plane and evaluate the Surface at the resulting grid points. This checks the sampled grid. It cannot certify the shape of the subdivision limit between samples.

Matching costs at most O(n²) for n columns. Sampling and storing the grid takes O(nm) for m rows, followed by the same limit solve as on a rectangular grid.

## 7. The Body

### 7.1 From the complex to topology

`OperationsWorld::subd_bodies(complex, name)` in `pm-operations` (`subd.rs`) adds one Body per component:

| Complex | World |
|---|---|
| vertex | Vertex at its point, without a tolerance |
| edge | Edge on its `NurbsCurve` over its range between its two Vertices; a ring edge without Vertices |
| chart | A local domain of `Surface::Subd` with its facing given by `reversed` and one Loop whose Lanes follow the four sides, each Lane a straight line in the parameter plane; a tube has two Loops of one ring Lane each (on the same ring Edge for a torus cut at its shift), a torus none |
| component, closed | a solid with one Shell |
| component, open | a sheet |

No tolerance is needed anywhere: the Curve of an Edge is an iso-curve of both its Surfaces, and a Vertex is the common corner of its Faces, each up to rounding. A test measures both for every part test and fails above a hundredth of the linear resolution. An Edge of the complex that is not sharp is marked smooth, as the features that read smoothness expect of an Edge between Faces that continue each other.

**Orientation.** A sheet faces as its cage is oriented. A closed component is a solid with its material inside: if the signed volume of the cage (the sum of the signed tetrahedra of its faces, fanned from their first vertex, against the origin) is negative, every Face is reversed; if it is within the tolerance of zero for its size, the conversion fails with `ZeroVolume`.

### 7.2 Names

| Object | Name |
|---|---|
| Body | `Body(F)`, F the cage face with the smallest number in the component |
| Subdivision Face | `SubdFace` of its least chart name, including any disambiguating links |
| Chart on a rectangle | `Patch(F, V)`, the cage face and cage vertex of its key |
| Chart on a cap cell or a corner frame at a cage vertex | `VertexCap(F, V)` |
| Chart on a cap cell or a corner frame at the face point of a cage face that is not a quad | `FaceCap(F, V)` |
| Edges, Vertices | by the Faces around them, as for every feature |

F and V are the names of cage elements (section 4.4), so the creator is the feature and the sources are names, never positions in a list. Rectangles of one level-1 cell that fall into different Faces (the rest of a cell beside a cap of level 2, the bands beside a semi-sharp crease) share a name and are told apart by the links the `Namer` gives same-named objects, by neighbourhood and location.

What this gives: moving vertices, changing tags of far edges and every operation that leaves the smallest cell of a rectangle in it keep the name of the Face. An operation that changes where the cuts run renames the Faces whose smallest cell changes; a reference to such a Face is resolved by the matching of `pm-naming` like any reference to a split or merged Face. With "Per cage face" a Face never reaches beyond its cage face, and its name changes only when that cage face or its irregular vertices change.

### 7.3 What the rest of the kernel sees

A subdivision Surface owns its control vertices, polygon connectivity, persistent element numbers, corner and crease tags and the charts evaluated by the layout. Editing changes the control cage and evaluates the affected charts. The live Body and the evaluator share their polynomial data. Each `Surface::Subd` carries a reference to the common definition and the chart index. A point has a chart index and two local knot coordinates. A similarity transform changes the placement and the local coefficients, keeping the shared definition. Boolean trims change the chart domains.

The existing single-domain algorithms continue to use `BodyRef::faces` and local `FaceId` values for intersection, certification, quadrature and tessellation. `BodyRef::model_faces` yields each connected trimmed Face once. A walk through the current Shell decides connectivity and follows the boundary across charts. Its cost for C chart domains with L Lanes is O((C + L) log C) time and O(C) temporary storage. A closed smooth cage has one model Face with no boundary Loops. A nonseparating crease retains both boundary Lanes even when there is a path around its end.

| Condition in order | Effect on the Face |
|---|---|
| An Edge is open or sharp | Keep a boundary |
| The Lanes lie in different Shells, definitions or placements, or in one chart | Keep a boundary |
| Per cage face was requested and the two charts belong to distinct polygons | Keep a boundary |
| The two charts share a smooth joint in the subdivision layout | Cross the joint |
| Otherwise | Keep a boundary |

A reference to a model Face names its seed chart persistently. Resolution follows the seed through the naming index and finds all connected chart domains on the current Body. References to individual charts in existing files keep their original meaning. Operations requiring one parameter plane refuse a pick spanning several charts. During display the mesh and field values follow the same chart order. The boundary contains only model Edges and their Vertices. The analysis sums chart areas and searches the trimmed domains for nearest points. STEP writes the polynomial chart maps as B-spline surfaces with the original trims.

### 7.4 Errors of the conversion

`SubdError`, each with the cage elements as names:

| Error | When |
|---|---|
| `Fold` | a Surface is not regular: its normal vanishes or turns over within a cell (`NurbsSurface::new` refuses it). Named: the cage faces of the cells |
| `Degenerate` | a cell has no extent: cage vertices of one face coincide within the linear resolution |
| `ZeroVolume` | section 7.1 |
| `Empty` | the cage has no face (the feature then builds nothing and does not fail; this error is for an operation that needs a surface) |
| `FanUnsupported` | a vertex inside the surface has two edges: no fan of the tables of 5.4 exists for it. The operations remove such vertices (section 6.2); an imported mesh can have them |

The surface cutting through itself is not detected by the conversion: it costs an intersection of every Face with every other. It is found by the first feature that meets it, as for any self-intersecting sweep or loft.

## 8. The feature, the session and the protocol

### 8.1 The feature

```rust
pub struct SubdFeature { header: FeatureHeader, definition: SubdDefinition, faces: SubdFaces }
pub struct SubdDefinition { cage: Arc<Cage>, matches: Vec<SubdMatch> }
pub enum SubdFaces { Merged, PerCageFace }
pub struct SubdMatch { chain: Vec<u32>, target: Vec<Reference>, continuity: MatchContinuity }
```

`Feature::Subd` regenerates in these steps:

1. **Matches:** each target is resolved (curves of sketches, Edges and pieces of either); the Match of section 6.3 is applied to a copy of the cage, in the order stored. A target that does not resolve fails the feature as any reference does; a chain whose vertices no longer exist fails with `MatchChainGone`.
2. **Surface:** the cage is expanded (section 6.4), its layout taken from the cache or built, the complex computed with the option `faces`.
3. **Bodies:** `subd_bodies` with the names of section 7.2.
4. **Naming** of Edges and Vertices and the check at the end of the feature, as for every feature.

The feature has no references besides its match targets, consumes nothing and creates only new Bodies; an empty cage creates none.

As built: a match stores the numbers of the vertices of its chain, the references to the curves of its target (curves of sketches, Edges and pieces of either, resolved with `Need::Many` and joined into one chain) and its continuity; they are applied in the order stored, each to the result of the one before. A target that does not resolve fails the feature with the error of the reference; a chain with vertices the cage no longer has fails with `Subd.MatchChainGone` (the position of the match and the names the vertices had); a tool that fails fails with `Subd.Match.<code of the error of the cage>` (the position of the match first among the numbers, the elements of the error as names); a G1 match whose target has no single Face beside it fails with `Subd.NoFaceBeside`. The file lists the matches after the cage; a file whose match has fewer than two vertices or no target is refused. It is mirrored, patterned and transformed as a Body; "regenerate anew in the mirror image" (pattern of features) reflects the positions of its cage and reverses its faces.

The optimization feature also uses `SubdDefinition`. Its tree entry opens the same editor on the generated result. A result with varying thickness can have two control cages. The profile and thickness open separately, and the feature intersects their solids when it regenerates. During editing, the app hides the source and masking Bodies. These visibility changes last until the editor closes.

| State of the optimization feature | Editable geometry | Regeneration |
|---|---|---|
| Saved setup | None | No solve |
| Successful optimization | One generated cage, or a profile and a thickness cage | Solve or reuse a validated checkpoint |
| Committed SubD edits | Both definitions if present, with their matches | Apply matches in profile then thickness order, expand symmetries, rebuild the solid, measure its mass and solve for displacement and stress |
| Failed regeneration of an edit | The saved definitions remain available for repair when the input state exists | No equilibrium or structural plot until the edited result regenerates successfully |

Editing the cages preserves the study inputs. Reanalysis leaves the control points as edited, so the resulting shape may exceed optimization limits. Running the optimizer again and accepting the result replaces the edited cages. Undo of the part restores the previous feature definition.

### 8.2 The file

The cage as in section 4.5, the symmetries (per component the number of its anchor face and its group: the planes or the axis as origin and three axes, written as they are held, so that what lies exactly on a plane still does after a file), the matches and the option, under the version of the part file. A cage without symmetry writes none. Opening checks the invariants of the cage.

A part file with a manually edited optimization saves the profile and optional thickness definitions together, using the same cage and match representation as a standalone feature. The file omits the solver checkpoint for this geometry. Saving while the editor is open records the current step of its history and excludes any temporary preview. Opening and closing a generated result without a change leaves its checkpoint intact.

### 8.3 The open cage in the session

```rust
struct Draft { cage: Cage, matches: Arc<Vec<SubdMatch>> }
struct OpenSubd {
    feature: Name, thickness: bool, draft: bool, history: Arc<History<Draft>>,
    previewed: Option<Draft>, input: State, faces: SubdFaces, chord: f64, shown: ShownSubd,
}
```

- `History<T>` is the history of the open sketch made generic (states, current, revision, a depth of at most `HISTORY_DEPTH` steps); the sketch and the cage use the same type. It lives in the lowest crate both reach (`pm-arena`).
- `draft` is true for a standalone SubD feature opened with an empty cage. Cancelling removes a draft in one step of the part history. An optimization is never a draft, even if an edit deleted all the cage faces.
- `previewed` is the cage the last preview made on top of the current state; an edit, an undo, a redo or the end of the preview drops it.
- `chord` is the chord the density of the meshes is chosen for; a request that changes the cage may give a new quality.
- `input` is the state before the feature: what is drawn around the cage and what Pull, Match and the creation tools take geometry from.
- `shown` remembers what the UI has (the version of the cage, and the surface: its layout, its complex, the positions it was made for, its meshes and the id of every face), so that every answer is a difference.
- While a cage is open, requests that change the part are refused, as while a sketch is open.

### 8.4 Requests

| Request | Effect | Answer |
|---|---|---|
| `OpenSubd { feature, thickness, quality }` | opens the main cage by default or the thickness cage when requested and present | the whole `SubdView`, and the base view |
| `EditSubd { ops, quality }` | applies the operations in order to the current state and pushes the result; all or none (an empty list pushes nothing) | the changed parts, `created`, `selection` |
| `PreviewSubd { ops }` | applies them to the current state without pushing; replaces an earlier preview | the changed parts against what is shown |
| `ReplaceSubdEdit { ops, quality }` | applies the operations to the state before the last step of the history and puts the result in the place of that step: the number typed after a drag is no second step. Refused with `WrongState` (`SubdCanUndo`) where there is no step | as `EditSubd` |
| `EndSubdPreview` | drops the preview | the changed parts back |
| `SelectSubd { query }` | a selection query (section 6.5) on the shown state | elements |
| `SubdFrame { elements }` | the frame of the surface at a selection of the shown state: the origin is the centre of the limit points of the vertices of the elements, the z axis the mean of the normals of the surface there (the z axis of the world where they cancel), the x axis along the first selected edge from its first to its second end, projected into the normal plane (the x axis of the world where there is no edge or it is along the normal), y right-handed. `Cage::selection_frame` computes it on the expansion of the cage, with the normals of `Cage::vertex_frames` | the frame (`SubdFrame`) |
| `SubdInfluence { elements, soft }` | the share of its motion every vertex takes in a Transform of the elements with a soft selection, on the shown state: 1 for the vertices of the elements, less for those that follow. `Cage::transform_weights` computes it with the weights Transform itself moves by, so that what the view colours is what moves | the numbers of the vertices that move, with their shares (`SubdInfluence`) |
| `UndoSubd { quality }`, `RedoSubd { quality }` | moves in the history | the changed parts |
| `CheckSubd` | the list of Check | findings with elements, counts |
| `ExportSubdMesh { what }` | the expanded cage or the shown surface mesh as OBJ text | the text (`SubdMesh`) |
| `FinishSubd { quality }` | writes the cage into the feature and regenerates the part | `SubdClosed` with the changed part |
| `CancelSubd { quality }` | drops the open cage; a draft feature is removed | `SubdClosed`, with the part if the feature was removed |

A request that fails answers with `RequestError::Subd` (an operation that fails, an element the cage does not have, a number that is no number) or `WrongState` (`SubdOpen`, `SubdClosed`, `SubdCanUndo`, `SubdCanRedo`, `SubdSurface`), and leaves the session as it was. The session refuses a request that changes the part, opens a sketch or opens another cage while a cage is open.

A drag is a sequence of `PreviewSubd` with one Transform, each from the state before the drag, followed by one `EditSubd` with the last. The queue of the client already drops previews that wait behind a newer one. An Alt drag is the same sequence with two operations in each batch: an `ExtrudeFaces` or `ExtrudeEdges` of distance 0 and a Transform whose elements are `Left`, the elements the operation before it in the batch left selected (`Applied::selection`; refused with `Request.NothingLeft` where there are none), so that the extrusion and the move are one step of the history. The space of a Transform is `World` (its directions are vectors of the world; the UI turns the spaces View and Selection into it with their axes) or `Normal` (its directions are coordinates in the frame of each vertex that moves: its limit point, the normal of the surface there, its first edge; `Motion::in_frame` reads the motion in each of them, also for the vertices that follow softly, with the pivot and the centre of a scaling staying points of the world). In the space Normal the elements of an image are moved as their sources, in the frames of the sources.

`SubdOp` is the wire form of `CageOp`: the same variants, elements as `SubdElement`, geometry of other features as `NameId`s that `pm-api` resolves into the `GeometrySource` (`SurfaceTargets`: the nearest point of the chosen Faces and the Faces of chosen Bodies, with the normal of the Face there, from `AnalysisWorld::nearest_on_faces`; none where it is not single), Curves and Surfaces of section 6.6. Import Mesh carries the text of the file. An element is resolved by its number in the cage of the fundamental domains; the image of every element it names goes to `Cage::apply_images` in the order `CageOp::elements` lists them, which the mapping finds by converting the operation twice, the first time with a placeholder handle per element met. A new variant of `CageOp` is one arm in each exhaustive match of the mapping.

As built: the geometry of other features is given by name. A tool that takes curves carries a list of `NameId`s (a tool that takes sections one list per section); the kernel resolves each name to a reference in the state before the feature (`State::resolve_all`), takes the objects it hits (curves of sketches, Edges, pieces of either, the kinds meowNURBS accepts) and joins their curves into chains by the one rule of the boundaries of planar Faces and meowNURBS fills (`BoundaryCurve::chains`: two ends are one corner within the sum of their tolerances; the chains come in the order of their first curve and run through it along its curve). A tool that takes a path, a rail or a target needs one chain (`Subd.NotOneChain` otherwise), and three curves at a point are `Subd.NotAChain`. A Face is given to From Faces by its Surface, its facing and its four sides in the parameter plane: the outer Loop cut at four corners (where the Lanes do not join tangentially), or, for a Face bounded by two rings (the mantle of a cylinder), the two rings and the straight segments of the parameter plane between their ends; any other Face has no sides and is `Cage.NotFourSided`. The four sides of a Face are `FaceAlgorithmsFaceRef::sides` of `pm-face-algorithms` and their Coons map is `coons_point` of `pm-geometry`, shared with Freeform ([freeform.md](freeform.md)), which lays its nets on the same four sides. Pull targets are Faces and Bodies; the surface beside the target of a Match with G1 is the one Face of each Edge of the target (an Edge of the boundary of a sheet), else `Subd.NoFaceBeside`. A Match flagged associative records itself in the state the history of the open cage holds, next to the cage, so that undo takes it back; `RemoveSubdMatch` removes one as a step of the history; `SubdView::matches` lists them; `Finish` writes them into the feature. The answers to `EditSubd` and `PreviewSubd` carry the largest `deviation` the operations of the request measured. The codes of every error that can reach the UI are listed in `SubdErrorCodes.ts`, which a test of the API writes with the protocol's types and a test of the UI checks against its dictionaries.

### 8.5 The view

```rust
pub struct SubdElement { kind: SubdKind /* Vertex, Edge, Face */, number: u32, image: u16 }
pub struct SubdView {
    feature: NameId, reset: bool,
    vertices: SubdVertices,   // buffers: number, image, position, flags (corner, frozen, on a symmetry plane, kind)
    edges: SubdEdges,         // buffers: number, image, the two vertices by number and image, sharpness, flags (crease, boundary)
    faces: SubdCageFaces,     // buffers: number, image, corner offsets, corners by number and image
    removed: Vec<SubdElement>,
    surface: Vec<SubdSurfaceMesh>, removed_surface: Vec<u32>,
    density: u32, can_undo: bool, can_redo: bool, previewing: bool,
    findings: SubdCounts, error: Option<SubdErrorView>,
}
pub struct SubdSurfaceMesh { id: u32, key: [u32; 2], kind: SubdFaceKind, positions: F32Buffer, normals: F32Buffer, triangles: U32Buffer, cage_faces: U32Buffer, cage_face_images: U32Buffer }
```

- Cage elements travel as numbers in buffers, not as `NameId`s. The rule of the protocol is that no id of the kernel crosses the wire; the numbers are the persistent numbers of the names, and `image` the group element of a symmetry. A name node per element would cost about a hundred bytes and a JSON object each, for up to 10⁵ elements per answer; a `NameId` is made only for what is referred to outside the mode.
- An edge and a face name their vertices by number and image, not by place in a buffer: a difference lists some of the elements only. The elements of the cage are the elements of the expanded cage; an element is identified by the number of its source and its image.
- The cage is sent as a difference against the version the UI holds, from the arenas of the persistent cage (`Cage::changes_since`): the elements added or changed, those that are gone, and those whose derived flags can have changed with them (the kind of a vertex follows from the tags and the faces around it, the boundary flag of an edge from the faces beside it). `reset` is sent for the first view, for a cage with symmetric components (its images are numbered anew with every expansion, so every element is sent) and for a cage the arenas cannot compare with the one the UI holds. The surface is a difference of its own and is never reset.
- The faces of the surface have ids that persist: a face keeps its id for as long as the surface has a face of the same cell and kind, across changes of topology and tags, and is sent only if its mesh differs; the faces of a cage whose layout is kept are compared by the node of their mesh.
- The flags of a vertex are the bits `CORNER`, `FROZEN`, `ON_SYMMETRY` and its kind (smooth, dart, crease, corner, automatic corner) from bit `KIND_SHIFT` up; those of an edge `CREASE` and `BOUNDARY`; its sharpness is a number (0 for a smooth edge and a crease).
- `findings` are the counts of Check (irregular vertices and the highest valence among them, faces that are no quads, boundary loops, automatic corners, sectors at a corner that are frames, whether the conversion is refused), recomputed when the tags or the topology change.
- `error` is a `SubdErrorView`: the code (`Surface.<variant>`) with the elements and numbers of the error.
- `surface` holds the meshes of the Faces of the complex that changed, `cage_faces` per triangle the cage face it lies on (for picking in the smooth display), `key` and `kind` for Show Patches.
- When the cage cannot be converted, the answer carries the cage, the error with its elements and no surface change: the last surface stays in view, dimmed by the UI.
- A face of the surface of a cage with symmetric components lies over the expanded cage; the mesh names the cage face of every triangle by the number of its source and its image.
- The density is chosen for the chord of the quality at the opening and after every change that is kept; a preview keeps the density it has, raised to the lowest density its layout allows.

## 9. The UI

### 9.1 Tab and commands

`CommandTab` gains `'subd'` between `surfaces` and `sketch`, with the commands of section 2 in eight panels (Cage with Edit SubD and Finish, Create, Modify, Shape, Symmetry, Select, Display, Inspect; the panels, their promoted commands and their menus are in [ui/command-toolbar.md](ui/command-toolbar.md)). Outside the mode the creation commands and "Edit SubD" (for a selected `Subd` feature or one of its Bodies) are enabled; a creation command inserts the feature, opens the mode and starts its tool. Inside the mode the tab comes forward as the sketch tab does for a sketch, and the tab the user worked on returns when the mode ends.

### 9.2 The mode

`Mode` of the store gains `{ kind: 'subd' }` with the feature, the cage and surface as received (typed arrays, replaced by difference), the selection (a set of `SubdElement`), the selection kinds, the display, the active tool with its parameters, and whether undo and redo are possible. `MODES.subd` registers:

- **`subdController`** (`modes/subd/subd-controller.ts`): what is pickable (the cage kinds that are on); click selects, with the toggle modifier extends; double-click on an edge selects its loop, on a face its face loop with the last selected face; a drag on a handle of the manipulator or on an element moves (section 9.4); a drag on empty space, or anywhere with the toggle modifier, is the box selection; Alt with a drag on a handle extrudes first; a click or a drag on the cage a creation tool shows makes it and ends the tool; keys: 1, 2, 3 for Box, Both, Smooth, Delete, B (while it is held the view shows the shape before the last change), Escape (gives up a drag, then ends the tool, then clears the selection), and the undo and redo commands, which the mode routes to `UndoSubd` and `RedoSubd`.
- **`SubdPage`** (`modes/subd/subd-page.tsx`): with something selected and no tool the settings of the handle (space, softness, and a button that starts Transform for exact values), with a tool its page (its parameters as fields with units and expressions, as on feature pages; Apply and Cancel of the tool). Below it, folded until they are opened: the selection as counts per kind, the matches, the display with the option Faces, and the findings of the last answer, which a check opens. The commands that end the mode are in the head.
- **confirmation** `finishSubd`, `cancelSubd`.

### 9.3 Tools

A tool is a module registered in `modes/subd/tool-registry.ts`, as the tools of the sketcher are:

```ts
interface SubdTool {
  id: string;                      // also the command 'subd.<id>' and the i18n key
  needs: SelectionNeed;            // what must be selected, for enabling and for the hint on the page
  parameters: ParameterSpec[];     // name, kind (length, ratio, angle, count, choice, flag, pick), default, range
  build(selection, values): SubdOp | null;   // null while incomplete
  preview: boolean;                // whether every change of a value sends PreviewSubd
  pointer?: PointerBehaviour;      // for tools driven in the view: picks, drags along an edge or a normal
}
```

The frame of the mode knows no single tool. A tool with all it needs and `preview` shows its result while its values change; Apply sends `EditSubd` and leaves `selection` of the answer selected. Tools without parameters (Crease, Delete, Loop) run at once. Picks of geometry outside the cage (targets, curves, planes, axes) use the fields of the feature pages.

### 9.4 The handle on the selection

**Editing the cage is direct.** As soon as something is selected and no tool but Transform is chosen, the manipulator stands on the selection: three arrows (move along an axis), three squares (move in a plane), three arcs (turn about an axis), three boxes (scale along an axis) and one box beside the centre (scale uniformly). The centre itself belongs to the selected element, so that what was just clicked can be dragged where it was clicked. No tool is chosen for a drag and nothing is applied after it: the release is the edit, one step of the history per drag. What a drag does depends on where it begins:

| The press is on | A drag | A click |
|---|---|---|
| a handle | moves, turns or scales by that handle in the axes shown; with Alt it extrudes the selected faces or boundary edges first, in the same step | selects the element under the handle; beside the cage nothing |
| an element of the cage | moves the selection along the mean normal of the surface there, whatever the space; an element that is not selected becomes the selection first | selects the element |
| an element, with the toggle modifier | is the box selection, which extends the selection | toggles the element |
| empty space | is the box selection | clears the selection |
| the cage a creation tool shows | makes the cage, ends the tool and then does what it does on an element | makes the cage, ends the tool and selects |

While a tool that works on the selection is chosen, no handle is shown and a drag anywhere is the box selection.

**One vertex** has no arcs and no boxes, since turned or scaled it stays where it is; with softness the arcs and the boxes return, for what follows.

**A normal seen end on** (shorter on the screen than `MIN_AXIS_PX`) gives a drag no direction. The way of the pointer up the screen is then the length outward, a pixel of it the size of a pixel on the model.

**Shift makes a drag ten times finer.** The drag follows a pointer of its own that goes a tenth of the way while Shift is held, so nothing jumps when it is pressed or released (`modes/fine-drag.ts`). While nothing is dragged Shift extends the selection as before.

**The number at the handle.** During a drag a field at the handle shows the length moved, the angle or the factor. After the release it takes a number: digits typed in the view go to it, Enter puts exactly that value in the place of the last drag (`ReplaceSubdEdit`, so one undo still takes the drag back) and gives the focus back to the view, Escape leaves the drag as it is. A length for a drag in a plane keeps its direction. No motion (a length or an angle of 0, a factor of 1) takes the step back. The field goes with the next drag, another selection, another tool, an undo or any other change of the cage. It is `modes/handle-value-field.tsx`, which any mode with a handle can use.

**The space** is Normal at first; World, View and Selection are buttons beside it on the page. In Normal every vertex moves in the frame of the surface at itself, so an arrow of a selected face spreads or gathers its corners on a curved surface, while a drag of the face itself moves it as a whole along the mean normal.

**The softness** is one amount: rings of edges, or a length along the edges, that follow the selection; 0 is off. With it set, the cage shows by colour how much each vertex will follow (`SubdInfluence`, [ui/subd-cage-view.md](ui/subd-cage-view.md)) before anything is dragged. Space and softness are kept across reloads, and the tool Transform starts with them and changes them (`modes/subd/handle-settings.ts`).

The manipulator is drawn on the overlay from the projected frame; a drag computes its amount on the screen (the travel of the pointer along the projected axis, in the projected plane, around the projected centre). The kernel applies the motion; the UI never moves a vertex. The manipulator is `modes/manipulator.ts`, shared with the control points of Edit Curve and the nets of Freeform ([class-a-surfacing.md](class-a-surfacing.md#handles)); what a drag of a handle means, as a shift, a turn or a scaling with one number, is `modes/handle-drag.ts`, shared with the nets and with the pages of features that hold a motion. In the mode, `modes/subd/manipulator-controller.ts` turns the pointer into an amount, `modes/subd/handle-amounts.ts` says what an amount is as one number, and `modes/subd/handle-moves.ts` shows it, makes it and keeps the last one for the field.

### 9.5 The viewer

The viewer gains a cage layer, drawn in WebGL as the model is (the overlay cannot draw tens of thousands of lines per frame). Its rules, cases, costs and constants are in [ui/subd-cage-view.md](ui/subd-cage-view.md); in short:

- `setCage(cage | null)` and `updateCage(changes)`: edges as lines (smooth, semi-sharp tinted by sharpness, crease and boundary each in their mark), vertices as dots (corner, frozen and on-plane in their marks), faces flat-shaded in Box, invisible but pickable in Both, absent in Smooth.
- `setSubdSurface(meshes)` and its update by id: drawn with the shading of faces; analysis shading (zebra, curvature) applies to it as to a preview.
- `setCageEmphasis(selected, hovered)`.
- `pickCage(screen, kinds)` → the nearest vertex within its pick radius, else edge, else face under the pointer, each of the kinds asked; in Smooth the face is the cage face of the surface triangle hit, and vertices and edges are picked at their limit positions' projections where the cage is hidden. `pickCageBox(rectangle, kinds)` → the vertices, and the edges and faces all of whose vertices lie in the rectangle, hidden by the cage or the surface or not.
- Marks and colours follow the rules of the viewer's palette; images of a symmetry are drawn dimmed.

### 9.6 Text and icons

Every label, tooltip, hint, unit and error text is in the i18n, English and German: the tab, the commands, the tools and their parameters, the kinds of elements, the findings of Check and every variant of `CageError` and `SubdError`. Every command has an icon drawn by the rules of [ui/icons.md](ui/icons.md).
### 9.7 What stage 6 built, and where it differs from the sections above

The cage layer of the viewer, the mode in the store, the controller, the page, the tab, the tool registry, the manipulator, the texts and the icons are built as written, with these differences and limits:

- **The mapping onto the viewer lives in the UI.** The store does not depend on the viewer, so the one mapping from the held cage and surface to the viewer's cage layer is `modes/subd/cage-feed.ts` of the UI package. The viewer's ids are the places of the elements in the arrays last given to it; the feed turns a hit back into the element.
- **The tab returns as after a sketch.** When the mode ends the tab of the features the user worked on (Features or Surfaces) returns, not the tab SubD the user may have started from, because the frame keeps one rule for every mode with a tab (`ModeModule.tab`).
- **Undo and redo are routed through `MODE_HISTORY`**, a table of the modes that have a history of their own (the sketch and the cage), which the commands `undo` and `redo` consult.
- **The viewer gained two calls the plan did not name:** `setSubdSurfaceDimmed` (the surface of a cage that cannot be converted is shown faded, as the faces of a model are) and `setAltPressTaken` (where a press with Alt on a handle of the manipulator is the UI's, not a move of the view).
- **Alt with a drag on a handle is one step of the history.** The values of the tool Transform have the flag `extrude`; with it the tool builds the extrusion by the distance zero (`extrudeInPlace`) followed by the Transform of `Left`, and the preview and the release send both operations as one batch, so one undo takes both back. The extrusion is not a request of its own that the drag waits for, and an Alt drag where nothing can be extruded is an ordinary drag.
- **Where the handle stands.** In every space it stands at the centre of the cage points of the selection, where the pointer picked them; only in the display Smooth, which shows no cage, it stands at the centre of the limit points, on the surface. Its axes in Selection and Normal are those of the frame the kernel reports for the selection (`SubdFrame`, asked again when the selection or the cage changes, not during a preview); the frame of an earlier cage stays shown until the answer for the new one arrives, and a frame of another selection is never shown. The amount of a drag is computed on the screen in the axes shown; in Selection it is turned into a vector of the world with them and sent in the space `World`, in Normal it is sent as coordinates (the axes of the world as the coordinates) in the space `Normal`, which the kernel reads in the frame of each vertex. The pivot of a turn or a scaling is where the handle stood when the drag began.
- **Per element frames of the space Normal are per vertex.** A vertex shared by several selected elements would have several frames if every element had its own; the frame of a vertex, not of an element, is the one rule, so a selected face moves each of its vertices along the normal of the surface at that vertex. The reply of `SubdFrame` therefore carries the frame of the selection only.
- **Every tool of section 2 has its command, its icon, its texts and a test of its `build`.** The tools that take objects of the model (Extrude Curves, Revolve, Sweep, Pipe, Loft, From Faces, Pull, Match) have fields of the parameter kinds `objects`, `sections` and `point`: the selection fields of the feature pages on the values of the tool, shown with the same box. A tool that has one starts with the first of them active; started from the model, outside the mode, with the selected objects its first list takes already in it, as the page of a feature starts with the selection (the sections of a Loft start empty: the selection does not say where one ends); while one is active the 3D view lets the pointer pick the kinds of the field (curves of sketches, Edges and pieces of them, Faces, and for Pull the Bodies of picked Faces), a press that finds none falls through to the cage, and Escape gives the pointer back to the cage before it ends the tool. The model shown around the cage is the base view, the state before the feature. The round primitives take a base plane and an offset as Box does; Revolve takes an axis of the world through a chosen point.
- **The matches the feature keeps are listed on the page** with their chain, their continuity and their target; the pointer over an entry highlights its chain in the cage and the first curve of its target in the model, and its button removes it with `RemoveSubdMatch`. The largest `deviation` of the last edit or preview is held with the cage and shown as a measured value.
- **The icons** were signed off by the user on 2026-12-08 ([ui/icons.md](ui/icons.md)).
- **A refused preview leaves no preview.** When the kernel refuses the values of a tool in a preview, the kernel still holds the preview of the values before; the store then ends it, so that the cage shown is the one the history has, beside the reason of the refusal. A newer preview that is already waiting is not touched. The commands of the selection queries are enabled by what each needs selected (Grow, Shrink and Linked need an element, Select between two of one kind), not only by whether they have a question to ask.
- **Every command of the tab has an end-to-end test.** The module comment of `app/e2e/subd-every-tool.spec.ts` lists every command and the test that drives it against both kernels; a unit test of the UI reads the table and the registry and fails for a command without a test.
- **A Boolean of a SubD box with a cylinder whose cap lies in the bottom plane of the box** failed at stage 6 with `Operation.Boolean.IntersectionFailed.Coincident`: the bottom of the cage is flat in the middle, so its NURBS Surface coincides with the plane of the cap. Since the contact of two Surfaces is classified on the pieces over their ranges (the band method of the intersection), coincident and tangent contact are no errors and these Booleans build: the part tests `boolean/pebble-united-with-a-cylinder-on-its-bottom` and its siblings in [subd-interop.md](subd-interop.md). The end-to-end test still uses a cylinder that crosses the face.

## 10. Costs and performance

A realistic large cage: 10⁴ faces, 10⁴ vertices, 200 irregular vertices; a typical one: 500 faces, 30 irregular vertices.

### 10.1 What is computed when

| Event | Work | Cost |
|---|---|---|
| a change of topology or tags | `CageTopology`, `Layout` (stencils) for the components that changed | O(elements); about 16 stencil points of about 10 weights per level-1 cell, 4 · 10⁴ cells: 6 · 10⁶ weights, 100 MB/s class work, target 100 ms for the large cage, measured in 10.4 |
| a change of positions (every frame of a drag) | the refined points whose stencils hold a moved vertex, the Faces that use them (the proof of regularity only for the pieces whose control points moved), their Edges and vertices, their meshes | O(moved · about 60 points) of work, and a copy of the lists of the Faces, Edges and meshes, O(Faces + Edges) shared references; target 4 ms for 100 moved vertices, measured in 10.4 |
| a new fan kind | its table, once per process | O(k³) with about 11 k unknowns; measured 3 ms for k = 5, 9 ms for k = 8, 200 ms for k = 32 |
| Finish | the complex, the Bodies, the naming, the check, the tessellation of the part | O(Faces); the tessellation of the kernel dominates (section 13, point 9) |

Inner loops (applying stencils, applying a table, evaluating a mesh) run over flat arrays without allocation or dynamic calls. Stencils are stored as one array of weights and one of indices with offsets per point. The build of the layout keeps what it collects for all faces in flat arrays as well: the chains of the sides, the pieces of the sides with their sites and keys, the places of the cells; the one list per point it still makes is that of the refined meshes of the levels (10.4).

### 10.2 The mesh of the display

Every Face is a rectangle of cells, so its mesh is a grid: each level-ℓ cell side has max(D / 2^(ℓ−1), 1) segments, D the density of the view, a power of two. Neighbouring Faces sample their common side at the same points, also across a change of level, so the meshes meet without negotiation. Points and normals come from the basis of the B-spline of each direction, computed once per parameter of the grid and not once per point, and the rows of control points that the points of one knot interval share are weighed by the basis of the other direction once for all of them; every point is what the evaluation of the surface at its parameters gives, bit by bit (`NurbsSurface::grid`). As built, not from the Bézier form of each cell, as this section first planned: the basis of the B-spline needs no extraction of the cells, and its values are those of every other evaluation of the surface, which the Bézier form would differ from in the last bits. The points along the sides are those of the Edges.

D is the smallest power of two for which the estimated chord error of every Face is within the chord of the requested quality (from the second differences of its control net, divided by 8 D²), at most `SUBD_DENSITY_MAX` = 16 and at most what keeps the triangles of the view under `SUBD_TRIANGLES_MAX` = 2 · 10⁶ (what the viewer draws at full frame rate on integrated graphics; the same order as a large part). D is chosen when the cage is opened and after each committed edit, not during a drag.

### 10.3 Memory

| What | Per unit | Large cage |
|---|---|---|
| cage with index and numbers | about 200 bytes per face | 2 MB |
| layout: stencils | 16 bytes per weight, about 150 weights per level-1 cell | 100 MB at worst; shared points are stored once, which brings a regular cage to about 25 MB |
| tables | (36 k) × (12 k + 1) × 8 bytes | 85 KB for k = 5, 220 KB for k = 8, 3.4 MB for k = 32, shared |
| surface | 24 bytes per control point, about 30 per level-1 cell | 30 MB |
| display mesh at D = 4 | 25 points per cell, 24 bytes each | 24 MB |
| history | the changed leaves per step | a few KB per moved-vertex step, the cage once per topology step at worst |

The layout is the largest item. It is dropped when the mode ends; a regeneration that does not edit builds it, converts and drops it.

### 10.4 Budgets

Three tests pin the four targets of this section, each on the part of the cost it can reach. All counters are deterministic, so they fail everywhere; a bound is the measured value plus 10% (`pm_trace::counter_bound`, rounded up to tens), which leaves room for a change that does the same work a little differently and fails a change that does more (an update that turns into a full rebuild). A time is checked only with `--perf`, as the README describes; it is the measured median plus 30%, rounded to tens, a regression gate and no claim that the target of 10.1 is met.

| Test | What it runs | What it bounds |
|---|---|---|
| part test `perf/large-cage-of-25-boxes` | the large cage (25 boxes of 8 × 8 × 8 faces in a grid of 5 × 5, apart: 9600 faces, 9650 vertices, 200 irregular vertices, option `Merged`) as one Subd feature, generated by `pm-testing subd large-cage-of-25-boxes` | its conversion to Bodies: the counters `curve_evaluations` and `surface_evaluations` (measured 267000 and 256200, bound 281820 each; the curves 256200 before the check of the Loops of every Face evaluated two Edges at the Vertex they share, whose cones decide every such pair of the cage, the rules of Vertex, Edge and Face) and the time of the feature `"Subd 1"` (measured 283 ms, 300 ms before the work on the layout, 297 to 323 ms with the check of the Loops on a machine loaded by other work; budget 390 ms: layout, surface, conversion, naming and check) |
| unit tests `cost_tests` of `pm-subd`, one per option | the same cage through the layout, the surface, an update of 100 moved vertices (scattered and neighbouring) and the update of the meshes | per option (`Merged`, `PerCageFace`): the faces, points and terms of the layout (the memory of the stencils), the control points of the surface, the faces and control points an update makes again, and that the meshes made again are exactly those faces; it prints the median of 15 builds of the layout |
| session tests `a_cage_of_ten_thousand_faces_merged_costs_in_time_and_bytes` and `a_cage_of_ten_thousand_faces_with_a_face_per_cage_face_costs_in_time_and_bytes` | a plane of 100 × 100 faces through `OpenSubd`, `PreviewSubd` of 100 neighbouring vertices and `EditSubd` with an Insert Loop | per option and request: the faces of the surface sent and the bytes of the envelope. With `Merged` the plane is one Face, so the bound is one Face per request; with `PerCageFace` the preview and the Insert Loop send 400 of the 10⁴ Faces |

The times of the unit and the session test are printed and never asserted. The measured values of the unit test, at the density 4:

| Counter | `Merged` | `PerCageFace` |
|---|---|---|
| faces of the layout | 1350 | 15000 |
| points, terms of the stencils | 38650, 241450 (3.1 MB) | 38650, 241450 (3.1 MB) |
| control points of the surface | 105750 | 329400 |
| 100 neighbouring vertices moved: faces, control points made again | 33, 2965 | 246, 5358 |
| 100 scattered vertices moved: faces, control points made again | 455, 51823 | 2338, 51370 |

The counters did not change with the work on the cost of a frame (below): it lowered the cost of what they count (a Face made again, a point of its mesh) and removed work that no counter sees (proofs of pieces that did not change, scans of the whole cage, the copy of all points), so no bound was lowered.

**The cost of a frame of a drag**, in the build with optimizations and one thread. The unit test prints the medians of 15 frames that move the vertices back and forth, in three parts: the update of the surface (`Layout::update`), the update of the meshes (`Layout::update_mesh`, at the density 4), and the release of the complex and the meshes the frame replaces. In ms:

| 100 vertices moved, large cage | Faces made again | surface | meshes | release | frame, before | frame, now |
|---|---|---|---|---|---|---|
| `Merged`, neighbouring | 33 | 3.40 → 1.54 | 4.14 → 1.46 | 0.06 → 0.05 | 7.6 | 3.1 |
| `PerCageFace`, neighbouring | 246 | 3.09 → 2.39 | 2.79 → 1.34 | 0.37 → 0.35 | 6.3 | 4.1 |
| `Merged`, scattered | 455 | 61.2 → 18.3 | 84.3 → 29.4 | 1.1 → 0.95 | 147 | 49 |
| `PerCageFace`, scattered | 2338 | 25.3 → 22.1 | 27.8 → 13.4 | 3.7 → 3.7 | 57 | 39 |

The target of 10.1, 4 ms for 100 moved vertices, is met with `Merged` (3.1 ms, which is also the default) and, within the noise of the measurement of a tenth of a millisecond, with `PerCageFace` (4.1 ms); 100 scattered vertices are far from it, because they reach 455 and 2338 Faces (open point 15). The layout of the large cage takes 28 ms with `Merged` and 56 ms with `PerCageFace` (target 100 ms, below); the stencils take 3.1 MB, far below the 25 MB estimated in 10.3, because the points shared by neighbouring cells are stored once. The complex no longer keeps the points of the layout (0.9 MB per complex): an update computes the points of the Faces it makes again from the positions.

Where the frame of 100 neighbouring vertices went, in ms (medians of 300 frames of the same drag, measured with timers in `Layout::update` that are not kept in the code; taken in several sessions at different load, so their sums differ from the table above by up to a millisecond):

| Part | `Merged` before | `Merged` now | `PerCageFace` before | `PerCageFace` now |
|---|---|---|---|---|
| Faces of the cage checked for coinciding corners | 0.16 | 0.02 | 0.16 | 0.03 |
| volume and orientation of the components | 0.18 | 0.005 | 0.27 | 0.005 |
| points: a copy of all of them, the stencils of those that moved | 0.09 | 0.05 | 0.33 | 0.09 |
| copy of the lists of the Faces, the Edges and the vertices | 0.03 | 0.03 | 0.4 | 0.4 |
| Faces: nets and the proof of regularity | 2.8 | 1.3 | 2.2 | 1.7 |
| Edges and vertices made again | 0.2 | 0.2 | 0.6 | 0.25 |
| meshes | 4.4 | 1.5 | 3.3 | 1.3 |

What changed and why the results are the same: the proof of regularity of a surface is per pair of knot intervals and depends only on the 16 control points (bicubic) that make the piece, so an update proves only the pieces whose control points differ from those of the Face before, 600 of the 1216 of the 33 Faces (`NurbsSurface::new_from`); the extraction of a piece fills one patch that is reused (a patch is 4.6 KB); the mesh of a Face evaluates the surface on its grid with the basis once per parameter and the rows shared by a run of parameters weighed once (`NurbsSurface::grid`), the same sums of the same products; only the faces of the cage at a moved vertex and only the components with a moved vertex are checked; the edges and vertices to make again are found from the Faces that were made again, not by a scan of all of them. Every control point, every point and normal of every mesh, every curve of an Edge and every vertex of the complex of the large cage, after the full conversion and after both updates, is bit for bit that of the code before, for both options; the tests below hold this for the pieces.

What remains is shared by both options and by the size of the cage: with `PerCageFace` the copy of the lists of 15000 Faces and 30000 Edges (shared references, each a count of an object in another place of memory) and their release take about 0.8 ms of the 4.1 ms of a frame; a list that is shared in blocks and copies only the blocks it changes would remove it, at the cost of changing the lists `Complex::faces`, `Complex::edges` and `SurfaceMesh::faces` from slices into a type of their own. The proof of the 600 pieces that changed is 1.0 ms of the 3.1 ms with `Merged`; the display of a preview meshed from the nets without surfaces (open point 12) would remove it from a drag.

**The cost of the layout**, in the build with optimizations (the test profile, with the assertions of debug builds) and one thread. The unit test prints the median of 15 builds. The table is from a benchmark that ran the code before and the code now alternately, 5 rounds of 41 builds of the layout of the large cage each, on a machine other work was running on: it gives the fastest of the 205 builds of each part (close to what a quiet machine takes) and, for the whole build, the median of the rounds (what a busy one takes). In ms:

| Part of the build | `Merged` before → now | `PerCageFace` before → now |
|---|---|---|
| queries of the cage at every vertex (kind, sectors, levels of the cells) | 4.8 → 2.6 | 4.9 → 2.7 |
| the first refinement, with a stencil per point: unit stencils, the sums of the rules, the lists around the points | 9.7 → 6.9 | 9.7 → 7.0 |
| the cells of the fans | 0.7 → 0.5 | 0.8 → 0.7 |
| cuts and groups of cells | 2.1 → 2.0 | 3.3 → 3.2 |
| rectangles: control net, store points, chains, keys, places of the cells | 12.2 → 7.2 | 20.8 → 19.3 |
| limit points of the vertices | 9.4 → 3.5 | 9.8 → 4.2 |
| order of the faces and the places of the cells | 2.4 → 0.4 | 7.2 → 1.9 |
| vertices, edges and sides of the faces (joints) | 3.0 → 0.9 | 30.4 → 11.6 |
| inverse index, components | 1.7 → 2.1 | 3.2 → 2.9 |
| whole build, fastest | 49 → 28 | 96 → 56 |
| whole build, median of the rounds | 53 → 34 | 137 → 70 |

Without the assertions of debug builds the fastest builds take 46 → 27 ms (`Merged`) and 92 → 50 ms (`PerCageFace`). The target of 10.1, 100 ms for the large cage, is met with a margin of 3.6 times with `Merged`, which is also the default, and of 1.8 times with `PerCageFace`; on the busy machine, by the medians, 2.9 and 1.4 times. The counters did not change: the work they count (faces, points, terms, control points of the layout) is the same, so no bound was lowered. The session test sends the same bytes and Faces; its times for the plane of 10⁴ faces fell where a layout is built (10.5).

Where the time went and what was done, each where the algorithm lives:

- The joints (vertices, edges and the edges along every side of a face) took 30 of the 96 ms with `PerCageFace`: a set and a map keyed by vectors of sites, an allocation per piece of a side for its sequence, its reversed copy and its group, and a vector per side of each face. They are flat now: the sites and the flags of all chains are two arrays (`Boundaries`), the sequences of the pieces and their keys two more, the vertex of every site a table, the cuts of a chain found by that table instead of a search, and the edges numbered by sorting the pieces on their keys, the first two sites of a key packed in one integer and the whole key compared only where those agree. The key of a ring is its least rotation, found in linear time. The edges, vertices and sides have the numbers and the order they had: edges by ascending key, owner the lowest face, vertices by ascending site.
- The faces were ordered by sorting records of several hundred bytes, and the places of the cells were a map from (cell, path) to a place. The order is sorted on the keys with the number of the face, and the places are a table with 4^(level − 1) entries per cell of the first level (`Locator`), which is what the paths of a cell are.
- The refinement and every combination of stencils made a new list at every addition of a point to a sum, and the limit point of a vertex cloned the stencils it combined. A sum of points is one operation now (`RefinePoint::sum`, the repeated addition on the zero), which a list sizes once from the lists it adds and merges in place from the back; the limit weights combine references. The sectors of every vertex of the cage were found three times (by the fans, by the data of the cage and by the limit points); `Fans` finds them once, and the kind of a vertex and the levels of its cells read the edges at the vertex without making their lists (`CageTopology::spokes`).
- The control net of a rectangle was read from the 16 points around every cell, and every cell computed them again; the points inside the lattice of the vertices of the cells are those vertices, and only the cells at the border of a rectangle reach beyond it. The test of the net compares the two ways on tubes, tori with and without a shift, boxes, creases and semi-sharp loops.

Every part of the layout and of the conversion of the large cage is bit for bit what it was, for both options. The hashes of the levels of the cells, the stencils of the store and of the limit points, the fans, the faces, the edges and the vertices of the layout, the inverse index, the places of the cells and the data of the cage, of every control point, knot, edge, vertex, mesh (points, normals, triangles, cage faces) after the conversion at density 4, of the control points and vertices after an update of 100 vertices, and the same hashes of the layout and the conversion of 25 more cages (cube, box, prism, polygon, sphere, tube, torus, tori with four shifts, helix, two cubes, creased loop and rectangle, dart, semi-sharp loops of 0.5, 1.5, 2 and 3, corner tags, plain and jittered grids) with both options at density 8, are those of the code before.

What remains is a list per point in the refined meshes (`Mesh<Stencil>`: 4.3 ms of the refinement and 2.6 ms of the unit stencils and the lists around the points, in every build), about ten lists per rectangle, five of which it keeps (the rectangles take 19 of the 56 ms with `PerCageFace`, where every cage face is a rectangle of 2 × 2 cells and the net of each cell is read from its neighbours), and the sides of the faces, which are lists per side because `ComplexFace::sides` is. A flat store for the points of the refined meshes needs `Mesh` to stop owning a list per point (open point 16).

### 10.5 Measured with the session (stage 5)

A plane of 100 × 100 faces (10⁴ faces, 10⁴ vertices), through the requests of the session (the two session tests `a_cage_of_ten_thousand_faces_…_costs_in_time_and_bytes`, one per option, print them; no assertion on a time), debug build with optimizations, one thread:

| Request | Faces: Merged (the plane is one Face) | Faces: Per cage face (10⁴ Faces) |
|---|---|---|
| `OpenSubd` | 136 to 141 ms, 11.6 MB (137 to 138 ms before the work on the layout; 180 to 270 ms before the work on the cost of a frame) | 316 to 323 ms, 17.1 MB (before the work on the layout: 364 to 375 ms; before the work on the cost of a frame: 320 to 440 ms) |
| `PreviewSubd`, 100 neighbouring vertices moved | 36 to 41 ms, 10.3 MB (145 to 185 ms) | 12 to 13 ms, 0.64 MB, 400 Faces (15 to 23 ms) |
| `EditSubd` with an Insert Loop | 141 to 147 ms, 10.4 MB (before the work on the layout: 167 to 171 ms; 200 to 210 ms before the work on the cost of a frame) | 242 to 246 ms, 0.69 MB, 400 Faces (before the work on the layout: 296 to 312 ms; 320 ms before the work on the cost of a frame) |

The unit of the surface sent is a Face, so with `Merged` a regular grid is one rectangle: a move of one vertex of it re-meshes and sends the whole rectangle (open point 15).

## 11. Tests

Every public function has unit tests for its normal case and the special cases its description names; every special case is tested against its general case. Beyond that:

| What | Test |
|---|---|
| refinement | a regular grid equals knot insertion of its B-spline; sharpness n equals n sharp steps; fractional sharpness blends; the two halves inherit; generic over the point type: stencils times positions equal positions refined |
| limit points | equal ten refinement steps within 10⁻⁹ of the size, for every kind of vertex and valence 3 to 12; equal the closed forms |
| cap tables, per fan kind and k up to 12 | residual of every constraint at rounding; weights of every point sum to 1; cyclic and mirror symmetry; outer layers equal the frames; the regular fan reproduces its frames; a planar fan gives a planar cap; normals of both patches agree along every smooth spoke at 33 points within the angular resolution |
| cap shape | for fans sampled from a sphere, a paraboloid and a saddle at three curvatures per cell: every patch regular for valence 3 to 12; the sign of the Gaussian curvature right on a grid of every cap for valence 3 to 8, and the set of valences above that lose it pinned as measured; the distance to the frames and to the tenth refinement of the same fan as fractions of the cell size, pinned as measured (section 13, point 1) |
| levels and cuts | every case of 5.3 and 5.8; every group is a rectangle; the cuts are the same for any order of the edges; "Per cage face" never crosses a cage edge |
| complex | every edge Curve equals the side of both its Faces at 17 points within a hundredth of the linear resolution; vertices likewise; Euler characteristic equals that of the cage; `update` equals a full `surface` for random moves, for a move that turns one component of a cage over (the others are shared), and for a move that degenerates faces or flattens a component (the same error as the conversion from scratch); a surface made from a previous one equals the surface made without it, for moves that fold it and moves that do not; the points and normals of a mesh are the evaluation of the surface at its grid, bit by bit, and the grid of a surface is its evaluation at every pair of parameters, bit by bit, for open, periodic, rational and pole surfaces and every order |
| operations | per operation: the normal case, every error, the invariants; pairs that undo each other (Unweld and Stitch, Flip twice, Mirror twice, Crease and Uncrease); Subdivide Exact keeps the surface; frozen vertices stay |
| symmetry | the two parts of an operation that builds and moves give the cage of the operation on a cage without symmetry; an operation given on an image equals the mirrored operation on the source; fold after expand is the identity; every row of the table of 6.4; the pairs of a radial seam |
| chains fitted to Curves | the limit curve passes through the samples; lines, circles, ellipses, NURBS; kinks become creases |
| Bodies | part tests under `kernel/parts/subd/`: each primitive, each row of 5.8, cages with every kind of irregular vertex: valid, counts as the tables say, volume and area against the tessellated limit surface, Evaluate › Continuity G1 at every smooth Edge and G2 between rectangles, the STEP round trip |
| names | moving vertices keeps every name; an Insert Loop far from a Face keeps its name; a reference from a Fillet to a crease Edge survives edits elsewhere |
| interoperation | section 11.1 |
| session and file | open, edit, preview, undo, redo, finish, cancel; refusal of part edits while open; the file round trip; a broken file is refused with the element |
| UI | Vitest for tools, the manipulator's amounts, the store; Playwright against both kernels: a box, a dragged face, an inserted loop, a crease, Finish, reopen, undo, symmetry, a Boolean with the Body |

### 11.1 Interoperation

One part test per row under `kernel/parts/subd/interop/`, each with a SubD Body from a cage with irregular vertices and a crease:

| Feature | Test |
|---|---|
| Boolean | a SubD solid united with, cut by and intersected with a box, a cylinder and a sphere; a SubD sheet as a trimming tool of a box |
| Fillet, Chamfer | on a crease Edge of a SubD solid; on the Edge a Boolean made between a SubD Face and a plane |
| Hollow | a SubD solid hollowed, open at a planar cut |
| Thicken, Offset Surface | a SubD sheet thickened; its Faces offset |
| Trim Surface, Extend Surface | a SubD sheet trimmed at a plane and at a cylinder; its boundary extended |
| Knit | a SubD sheet knit with a Planar Surface on its boundary loop into a solid |
| meowNURBS | a hole in a SubD sheet (deleted Faces) filled G1 and G2 |
| Delete Face | Faces of a SubD solid deleted; Delete and Patch across a cap |
| Extrude, Revolve, Sweep, Loft | an Extrude up to a SubD Face; a Loft through a SubD boundary loop and a sketch |
| Surface Sketch, Split Line | a sketch on SubD Faces across smooth Edges; the Faces split |
| Hole | a hole into a SubD solid from a sketch above it |
| Mirror, Pattern, Transform | of a SubD Body, also united with its mirror image |
| Sketch | Convert Entities and Pierce on SubD Edges; a dimension to a SubD Vertex |
| Evaluate | Measure, mass properties, zebra, curvature, comb and continuity on SubD Faces and Edges |
| STEP | export and round trip |
| Curves into the cage | Extrude Curves, Revolve, Sweep, Loft, Pipe and Match from lines, arcs, ellipses, splines of sketches and from Edges on NURBS and intersection curves; Pull onto planes, cylinders, tori and NURBS Faces; From Faces on a cylinder, a loft and a blend Face |

A row that fails because of the SubD Body (its topology, its geometry, a tolerance) is a bug of this work and is fixed. A row that fails with a documented limit of the other feature on NURBS Faces is recorded with that feature's error as its expected result and listed in the README under that feature; it is not worked around here.

The result of the tests, row by row: [subd-interop.md](subd-interop.md).

## 12. Stages

Progress is measured against the principle: a stage is done when its part of sections 4 to 9 is built as written, its tests of section 11 exist and the gate is green. A stage that finds the document wrong stops and reports; the document is corrected first.

| Stage | Content | Needs |
|---|---|---|
| 1 | `pm-subd`: the crate and its place in `layers.toml`; `Cage`, numbers, `CageTopology`, `CageBuilder`, `Cage::check`; the tokens of the names in `pm-naming`; refinement generic over the point type; `History<T>`; the primitives Box and Plane as the first `CageOp`s with `Cage::apply` | |
| 2 | the surface: cells and levels, frames, limit points, cap tables, cuts, `Layout`, `surface`, `update`, `Complex`, the queries, the display mesh | 1 |
| 3 | the topology operations of section 6.3 and the shared rules of 6.2 | 1 |
| 4 | `subd_bodies`, `Feature::Subd`, the file, `FeatureSpec::Subd`, the part tests of the primitives and of the rows of 5.8 | 2 |
| 5 | the session (`OpenSubd`), the requests and the view of sections 8.3 to 8.5 | 2, and 3 for its operations |
| 6 | the UI: the cage layer of the viewer, the mode in the store, the controller, the manipulator, the page, the tab, the tool registry with Transform, the selection kinds and the first tools; i18n and icons | 5 (its protocol types) |
| 7 | the remaining operations, each with its wire form, its tool, its texts and its tests: the remaining primitives; shape operations; tags; selection queries; symmetry; creation from Curves; Pull, Match, Interpolate, From Faces; Import and Export; Check | 3, 5, 6 |
| 8 | the interoperation tests, the end-to-end tests, the budgets, the README and the links from the other documents | all |

Stages 2 and 3 run side by side, as do 4 and 5 once 2 is merged, and the groups of stage 7.

## 13. Open points

Each is a measurement or a decision the stages will meet. None may be closed by a threshold fitted to one cage.

1. **The shape of the caps at high valence.** Measured (2026-12-07) on fans sampled from a sphere, an elliptic paraboloid and a saddle: the caps keep the sign of the Gaussian curvature for valences 3 to 8 on all three; from valence 9 (paraboloid) or 12 (sphere, saddle) they lose it in places, as the frames do from valence 8 to 11. The cause is the Catmull-Clark limit surface of such a fan, not the frames and not the objective of the cap: the exact limit surface of the same fans (a star of 10 × 10 faces per sector refined three and four times, evaluated on the regular patches outside the quarter of a cell around V, K / K₀ on a grid of 9 × 9 per cell, the same at the three curvatures per cell of the survey to within one valence) has Gaussian curvature of the wrong sign from valence 11 on the sphere, 8 to 9 on the paraboloid and 12 to 13 on the saddle (its smallest K / K₀ at 12 cells: −0.47, −1.88, −0.01), in the same part of the cells as the frames, between 0.4 and 0.9 of both parameters, and the cap keeps the sign at most one valence further than the limit surface does. The cells beside the cap cell keep the sign for 12 cells on the sphere and 9 on the paraboloid (smallest K / K₀ 0.11 and 0.17), so the sign is lost inside the cap cells, where the cap is joined C1 to a rim of the limit surface whose K / K₀ runs from 0.1 to 2.3 there. Measured as ways to keep the sign further, each with the constraints of 5.4 unchanged, and not adopted: (a) the objective nearest not to the frames but to a guide, the frame plus (1 − u)² (1 − v)² times a quadratic in (u, v), chosen so that all guides of a fan have the second-order expansion at V of one quadratic of the chart (the layout of 5.4), fitted to the points of the fan by least squares, with the limit point as its value at V: the caps lose the sign earlier (the saddle with 3 cells, the paraboloid from 7 cells) and lie 0.06 to 0.19 of a cell from their frames instead of 0.005 to 0.02; (b) the same quadratic fitted by least squares to the second-order expansions of the frames in the cells: the caps lose the sign from 5 cells on, because the second derivatives of the frames at V contain the parametrization of the rows taken from the neighbouring cells, which a quadratic of the chart does not have, while the identity of the G1 join with (1 − u)² gives the cap a parametrization of its own at V, so a common expansion in the chart is not the expansion any cap of 5.4 has; (c) as the guide the exact surface in the chart, or in the parametrization of the frames (for the paraboloid and the saddle, which are quadratic in the chart): the caps lose the sign from 8 cells (paraboloid) and 12 cells (saddle), where the caps nearest to the frames lose it from 9 and 12, and with only the position fixed on the outer sides, from 9 cells (paraboloid); (d) the objective in the metric of the chart of each cell instead of that of the parameters: no better than the parameters; (e) a local search over the free unknowns for K / K₀ near 1 found no cap with the sign for 9 and 12 cells on the paraboloid (not a proof that none exists). Along a crease or boundary between regular cells the curvature across it is zero by the rule of the phantom row, so the Gaussian curvature vanishes there on any cage; this is the standard behaviour of the boundary of a Catmull-Clark surface. At a dart and at an irregular sector of a crease vertex that does not hold: the second derivative of a frame across a sharp spoke is its value at V times the cube of the distance to the far end, and on convex shapes the frames, and the caps with them, have Gaussian curvature of the wrong sign within three quarters of a cell of the sharp spoke (on a saddle they keep the sign); for darts of three and four faces on a sphere the cap also loses it in cells away from the crease where its frames keep it. The tests pin both as measured. Valences above 8 are legal and stay so; Check lists the valence of every irregular vertex. Should fair caps for high valences be wanted, the frames and the objective are not the place to change, as the measurements above show: a cap that is fairer than the limit surface inside its cells needs freedoms that the constraints of 5.4 do not leave (candidates, none tried: more patches per cell, a higher degree, outer layers that are not those of the limit surface), and where the limit surface loses the sign beside the cap cell too (the paraboloid at 12 cells), keeping it would change the surface itself and so what a cage means to the tools it is exchanged with. Fair ends of creases are not covered by these measurements.
2. **Cap level.** Caps cover level-1 cells, so on a very coarse cage (a cube) the whole surface is caps and no cell is an exact piece of the limit surface. If the shape tests show the caps of coarse cages departing from the limit surface more than is acceptable, the minimum level of a cap rises to 2 for every cage, as one constant of the rule in 5.3, at four times the Faces around each irregular vertex.
3. **Faces without Loops and ring Edges on periodic NURBS** (a torus or a tube of quads as one Face). The topology allows them; the interoperation tests show whether every feature handles them on a NURBS Surface as on a torus or cylinder. A feature that does not is fixed in that feature; the conversion does not cut bands open to avoid it. Measured so far: the check at the end of a feature, the continuity measurement and the STEP round trip accept the torus without Loops and the tube with ring Edges.
4. **Edges that are sharp at one end and smooth at the other** (the spokes of corner frames, the crease spoke of a dart). To be measured: how Fillet, Hollow and the classification of convexity treat them.
5. **Corner sectors of two faces and of four and more** are corner frames, G0 across their spokes. A G1 construction for them needs the unsymmetric form of the G1 identity (a second function scaling one side), with spokes of lower degree; it can replace the frames later without changing anything outside the cap cells.
6. **Names of rectangles under topology edits:** how many references survive typical edit sequences is measured in the name tests; if too few do, "Per cage face" becomes the default rather than the naming gaining rules.
7. **Match and Knit:** a matched boundary follows its target within what the count of its vertices allows. Whether Knit then joins the sheet to the target's Body depends on that distance against the largest local tolerance; the Match tool reports the distance, and the test of 11.1 fixes a count that knits.
9. **The tessellation of the finished Body** runs through the general path of the kernel, per Face a constrained triangulation, although every SubD Face is a rectangle. If Finish on the large cage misses its budget because of it, a rectangle path in the tessellation (an optimization tested against the general path) is the answer.
10. **G1 Match to more than the first row** and G2 matching are not planned.
11. **A Face that meets itself along the cut of a shifted torus** (section 5.5) has no form in STEP as one Face: a reader takes every Edge used twice by one Face for a closure of its Surface. The writer writes it as the two Faces its parameter rectangle falls into when cut along a line of the closing direction through the middle, each on its half of the Surface, with the Edge of the line as one Edge more (the module comment of `step_write.rs`); the shifted tori of `kernel/parts/subd/` and the twisted sweep of a ring come back from STEP as two Faces, an Edge and a Vertex more (`pm-testing step`). Still refused (`StepWriteError::Seam`): a Face whose Surface is periodic in neither direction or in both, whose loops reach into each other across every such line, or whose pieces do not close along it.
13. **The partners of a radial seam are found by position.** The fold pairs a vertex on the second half-plane with the vertex on the first that lies at its turn, and two candidates at one place (a copy an operation just made at distance 0) are told apart by their order. A decision about topology should not rest on positions: the rule to build is that a seam vertex stores the number of its partner, set when the symmetry is established and carried by every operation that copies or splits a seam vertex.
14. **Pull onto targets that do not share the symmetry.** Pull in limit mode is computed on the expanded cage, and every image is pulled to its own nearest point of the targets; that is the symmetric result only when the targets have the symmetry of the cage. The rule: under a symmetry the targets seen by an image are the images of the targets (the source of the geometry is carried by the group element of each image), so that an image is pulled to the image of its source's target.
15. **The display unit is a Face.** A rectangle of many cells is one Face, so a move of one of its vertices re-meshes and sends the whole rectangle (10 MB for the plane of 10⁴ faces, section 10.5), while the same cage with the option "Per cage face" sends 400 small Faces for 100 moved vertices. A mesh per block of cells of a rectangle (the cells a vertex reaches, 16 per vertex at most) would send what moved; it is an optimization of the display, tested against the whole-Face mesh, and independent of the Body. Weighed with the cost of a frame (10.4): 100 neighbouring vertices make 33 Faces of `Merged` again, whose 21105 mesh points cost 1.5 ms, and about half of the pieces of those Faces did not change. A mesh that keeps the points of the pieces that did not change from the Face before would copy the arrays of the Face instead (about 5 MB per frame for these 33 Faces; an estimate, not measured), which costs about as much as it saves; for 100 scattered vertices, 455 Faces and 29 ms of meshes, it would save most of it. Not built: the target of 4 ms for the drag of 100 neighbouring vertices is met without it, and what the UI receives stays one mesh per Face.
12. **The cost of the regularity proof.** Building a `NurbsSurface` proves it regular, and that proof is about four fifths of the time of a conversion (90 of 114 ms on the large cage). An update proves only the pieces of a Face whose control points moved and takes the others from the Face before (`NurbsSurface::new_from`), 600 of 1216 pieces for 100 neighbouring vertices and 1.0 of the 3.1 ms of the frame; 100 scattered vertices make 455 Faces again, 18 ms for the surface. If drags of scattered selections need more, the display of a preview can be meshed from the nets without building Surfaces (the fold check then runs when the edit is committed), as an optimization tested against the general path.
16. **The points of the refined meshes are lists.** `Mesh<P>` owns a list of points and the layout instantiates it with `Stencil`, a list of terms per point: 38650 lists for the first level of the large cage, each made by the refinement, copied into the store when a face reads it, and dropped with the level. A store of the same flat form as `PointStore` for the points of a level (one array of indices, one of weights, offsets per point), which the refinement writes the sums of its rules into and the cap tables and frames read from, would remove the 38650 allocations and the merges of lists in the refinement (the refined meshes take 7 ms of the build with both options, the limit points 3.5 to 4.2 ms), at the cost of `Mesh` and `RefinePoint` handing out points by index instead of by reference (`Mesh::points` is used by the cap tables, the frames, the limit weights and the tests). Not built: the target of 100 ms is met with the lists, and the change reaches every user of `Mesh`.

## 14. Sources

For the design:

- Every CAD package converts the cage to NURBS Faces before Booleans and fillets; none runs them on the cage.
- The rule of OpenSubdiv (DeRose, Kass and Truong) is the common exchange form (USD: `creaseSharpnesses`, `cornerSharpnesses`, `interpolateBoundary`).
- Live symmetry, loop and ring selection, soft selection, a display toggle between cage and surface and a transform manipulator are universal.

**Literature.**

- E. Catmull, J. Clark: Recursively generated B-spline surfaces on arbitrary topological meshes. Computer-Aided Design 10 (1978).
- T. DeRose, M. Kass, T. Truong: Subdivision surfaces in character animation. SIGGRAPH 1998 (semi-sharp creases).
- H. Biermann, A. Levin, D. Zorin: Piecewise smooth subdivision surfaces with normal control. SIGGRAPH 2000 (boundaries, corners, why plain rules fail at concave corners).
- J. Stam: Exact evaluation of Catmull-Clark subdivision surfaces at arbitrary parameter values. SIGGRAPH 1998.
- M. Nießner, C. Loop, M. Meyer, T. DeRose: Feature-adaptive GPU rendering of Catmull-Clark subdivision surfaces. ACM TOG 31 (2012) (refine only near irregular vertices and creases, patches elsewhere).
- J. Peters: Patching Catmull-Clark meshes. SIGGRAPH 2000. C. Loop, S. Schaefer: Approximating Catmull-Clark subdivision surfaces with bicubic patches. ACM TOG 27 (2008) (the natural bicubic patches of a fan, which are only C0 across spokes).
- K. Karčiauskas, J. Peters: Improved shape for multi-surface blends. Graphical Models 82 (2015); Can bi-cubic surfaces be class A? Computer Graphics Forum 34 (2015) (G1 caps of degree 5 and 3 for bicubic splines, the reparametrization used in 5.4).
- D. Eppstein, M. Goodrich, E. Kim, R. Tamstorf: Motorcycle graphs: canonical quad mesh partitioning. Computer Graphics Forum 27 (2008) (partitions of quad meshes into rectangles by tracing from irregular vertices).

No code of another project is used. The rules of 5.1 are implemented from the papers, the caps from the derivation in 5.4.
