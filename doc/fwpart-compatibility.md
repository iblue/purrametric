# Opening part files of the earlier application

Status: plan. The feature documents it links are signed off; the table "Order of building" says which are built.

## Goal

Every part file of the earlier application (`.fwpart`, format `formwerk-part`) opens in this application as a part of this kernel that builds the same bodies, and stays editable: its sketches keep their constraints and dimensions, its features their parameters and references, its variables their expressions. Users of the earlier application lose no part and no capability they relied on.

## Principle

**An old file is translated, feature by feature, into features of this kernel that do the same; it is never interpreted by a second implementation.** Where this kernel lacks a feature or an option the earlier application had, the feature is built in this kernel by its own rule, signed off first, and the translation maps onto it. The translator holds no geometry of its own.

The references of an old file name objects by the names of the earlier kernel, whose split and history suffixes (`F15.S.e2~1`, `F65.S.e9@F73.1~8`) follow its own order of computation and cannot be derived from the file. So the earlier kernel regenerates each file once and adds where its references resolved to, in space (the block `located`, described in the module documentation of the translator, `kernel/crates/testing/src/fwpart.rs`); the translator finds the objects of this kernel at those places.

## Open points

### Prerequisites

1. **The locator.** The tool of the earlier code base that writes the block `located` is lost: no file on disk carries one. It is rebuilt in the earlier code base. Besides the faces, sheets, sketch frames and points it wrote, the feature documents need from it: the placements of inserted parts, the elements, signs and held values of mates, the placements of pattern copies and the lumps of exploded keys ([assemblies.md](assemblies.md), [mates.md](mates.md)); the side a rib was built on and the directions of the chains of a thin feature (`located.ribs`, `located.chains`; [rib.md](rib.md), [thin-features.md](thin-features.md)); the curves of curve features (`located.curve`; [curve-features.md](curve-features.md)); the ends of a variable fillet ([fillet-variable.md](fillet-variable.md)); the corners of the net and the positions of the nodes of a Freeform ([freeform.md](freeform.md)); the direction a surface extrude went where the file does not tell its sign (`located.direction`: of curves without a `direction`, and of an Edge or the axis of a Face as its `direction`; [surface-features.md](surface-features.md#extrude-a-profile-of-curves-in-space)). Until it exists, the translation of every feature is tested on small old parts written in the tests, and the part tests on the files of the corpus do not run.
2. **How a user's file gets its block `located`.** Open, and the user's to decide. The old kernel has to regenerate the file once. Either the new application carries the old kernel as a module of its own that is loaded only when an old file is opened, or a last release of the earlier application writes located files and every user converts every file by hand while that application stays online. Recommendation: the module. The user then loses no part without doing anything, and a file opened once is saved in the new format; the price is the old kernel shipped frozen, which nobody extends.
3. **Sketch constraints.** The translator brings sketches as solved geometry without constraints and dimensions; it maps them onto the constraints of this kernel (each old constraint has a counterpart; `raddiff` gets one by [sketch-radius-difference.md](sketch-radius-difference.md)). The 168 dimension expressions of the corpus carry over with it ([variables.md](variables.md)).
4. **The translator in the product.** It moves from `pm-testing` into a crate of the product, reports codes for the i18n instead of English text, keeps a feature that fails in the tree as failed, and `OpenPart` recognises the old format.

### Order of building

Each row is built as one piece of work, by its document, and merged when the gate is green. A row waits for the rows named under "After". At most three rows are in work at a time.

| # | What is built | Documents | After | Status |
|---|---|---|---|---|
| 1 | The sweep takes every spine: a rational NURBS curve by its higher derivatives, a Curve on a Surface by its fit in space | [pipe-cut.md](pipe-cut.md) (Open points, 2), [curve-features.md](curve-features.md) (principle 6), [sweep.md](sweep.md) | | built |
| 2 | Variables and expressions | [variables.md](variables.md) | | built |
| 3 | Variable fillet, stage 1 | [fillet-variable.md](fillet-variable.md) | | built |
| 4 | Move Face, with the rule of the local face operations | [local-face-operations.md](local-face-operations.md), [move-face.md](move-face.md) | | built |
| 5 | Draft | [draft.md](draft.md) | 1, 4 | built |
| 6 | Dome, with the pole of the sweep Surface before it | [dome.md](dome.md) | 4 | not built |
| 7 | Lip and Groove, with the shared pieces of the tools along Edges | [edge-sweeps.md](edge-sweeps.md), [lip.md](lip.md) | 4 | built |
| 8 | Pipe Cut | [pipe-cut.md](pipe-cut.md) | 1, 7 | not built |
| 9 | Fillet profiles: curvature continuous and chord width | [fillet-profiles.md](fillet-profiles.md) | 3 | built |
| 10 | Full round | [fillet-full-round.md](fillet-full-round.md) | 9 | not built |
| 11 | Freeform and Rebuild Face, the sides map | [freeform.md](freeform.md) | | built: kernel, file, session, protocol, UI and translation, on the sides map (the box map, the mode Tolerance, `extend` and `shrink` are later stages, freeform.md, State of the implementation); the part tests of its files of the corpus run once the locator writes `located.faces` and `located.freeform`, point 1 |
| 12 | Radius difference dimension | [sketch-radius-difference.md](sketch-radius-difference.md) | | not built |
| 13 | Thin Extrude and Revolve | [thin-features.md](thin-features.md) | | built (the part tests of its files of the corpus run once the locator writes `located.chains`, point 1) |
| 14 | Rib | [rib.md](rib.md) | 13 | built (the part tests of its files of the corpus run once the locator writes `located.ribs`, point 1) |
| 15 | Curve features, with Project Curve | [curve-features.md](curve-features.md), [project-curve.md](project-curve.md) | 1 | built |
| 16 | Edit Curve | [edit-curve.md](edit-curve.md) | 15 | built |
| 17 | Extrude of curves in space; its table of cases is written into [surface-features.md](surface-features.md) first | [curve-features.md](curve-features.md) (Open points), [surface-features.md](surface-features.md#extrude-a-profile-of-curves-in-space) | 16 | built (the part tests of its files of the corpus run once the locator writes `located` and `located.direction`, point 1) |
| 18 | STL export | [stl-export.md](stl-export.md) | | built |
| 19 | Interference detection: the function and the command for parts | [interference.md](interference.md) | | built |
| 20 | Assemblies | [assemblies.md](assemblies.md) | | kernel, file, session, protocol and UI built; the translation of mates, component patterns and lumps not built |
| 21 | Mates | [mates.md](mates.md) | 20 | built: the standard, advanced and mechanical mates in kernel, file, session, protocol and UI (page with the kinds the kernel answers for its pair, tree, drag, an icon of each kind, the degrees of freedom in the status bar), tested end to end; the translation of old mates not built: it needs the elements, signs and held values of each old mate from the block `located` (prerequisite 1) (mates.md, State of the implementation) |
| 22 | Interference detection in assemblies | [interference.md](interference.md) | 19, 20 | built |

Later stages that the documents name and no old file needs (the apex of a variable fillet, sharp Edges inside the sets of a full round, tube Faces and Edges that follow in a Freeform, Translate and Rotate of Move Face, sheets in the local face operations) are not rows of this table.

### Left open by the building

What the building of the rows above left open, beyond what each row's document lists under its own state:

1. **Rows not started:** 6 (Dome), 8 (Pipe Cut; row 7, which it waits for, is built), 10 (full round) and 12 (radius difference dimension).
2. **A fillet whose result hangs on the last bits of its input** (the round of the bowl, `kernel/parts/bugs/rounds-of-the-mouth-and-the-pocket-edges-of-a-bowl-*`, which flips between built and `Operation.Blend.Unclosed` for shifts of its sketch far below the linear resolution). The cause is found: the exact formulas of a curve against a surface (line and circle against a plane, line against a cylinder, circle against a sphere, a cone and a torus) drop a crossing that lies a rounding past the end of the curve's range. A change that makes every exact formula decide the ends of its range by the rule of the general algorithm (a curve that ends within the tolerance of a surface meets it at its end) is on the branch `topic-ad3d3c5` (its first form on `wip/curve-ends-on-surfaces`), tested against the general algorithm for every exact formula at both ends of its range. With it all part tests build the same Bodies bit for bit, and the two regression tests of the bowl hold; 78 part tests exceed their counters (root steps +3.1 % over all features, the time within the spread of the measurement). It is not merged: it decides the end in a place of its own beside `Band::at_end`, and the readers of a point at the end of an Edge do not take it as the corner first, which deviation 5d of the intersection plan asks for before any counter rises. Open for the user: release the counters, or build those two first.
3. **Whether curves lie in a plane is still decided by more than one function:** the fit of the Sweep's profile and two duplicates remain beside the plane rule ([surface-features.md](surface-features.md), "Extrude: a profile of curves in space", As built).
4. **Walkthroughs:** the rows 7, 13, 15, 16, 19 and 22 have none. The runner and the generator of the walkthroughs know their two catalogs by name; a runner that takes a catalog by one interface comes first.
5. **The release build of the part-test runner** exceeds the memory limit of 6 GB; the binary of the test profile was used instead.
6. **Translation:** besides what waits for the locator (prerequisite 1), the direction of an old surface extrusion translates for an axis, a line of a sketch and an Edge only ([surface-features.md](surface-features.md)).
7. **Decided while building without the user, to be confirmed:**
   - The rebuild of a curve corrects its parameters in three rounds, the number of the earlier application; the rounds bring a small part of what the correction could give, and carrying it to its end does not converge ([edit-curve.md](edit-curve.md), principle 2 and open point 2).
   - The index of names has no limit above which an object is left out, and copies 1.43 times the leaves of its maps per feature ([names.md](names.md)).
   - A side Face on a stretch of two curves is the merged side of both; a reference of the old form `Side(a, b)` on a region of a Face, saved before, is lost ([names.md](names.md)).
   - The full check finds Lanes of a Face that cross, at about 6.4 to 7.0 % of the time of the features against 3.5 to 4.6 % before (the bottom-up construction).
   - A coupling mate relates the motions from the poses its solve starts from and keeps no phase between solves ([mates.md](mates.md)).
   - A surface Extrude of curves without a sketch plane takes a chosen direction as given ([surface-features.md](surface-features.md)).
   - Not decided: a Freeform Face whose Edge held G1 meets an Edge held G0 at a corner misses the rule of continuity with few spans ([freeform.md](freeform.md), State of the implementation).

### Not yet designed

Options of the earlier application without a counterpart and without a document yet: the vertex chamfer, Extrude from a face, sweep guides (modes scale, stretch, turn), loft start and end conditions, tangency per guide and centre line, the fairings of the old fill (thin plate, minimum variation, minimum curvature, tension), Extend Surface with the shapes linear, soft and reflective and up to a surface, the mutual trim, a knit with its own tolerance, a cutting thicken, Cut With Surface, the plane tangent to a surface, the axis feature, the curve, fill and sketch-driven patterns, Delete Body keeping the bodies named, a mirror of a sheet onto its own image, Insert Part into a part and mates between the bodies of a part, the planes and axes of an assembly, the physical material of a part with its density (mass in the bill of materials), drawings, and the materials `pom` and `nylon`. Features this kernel has and the translator does not map yet: Helix, Hole, rotating Transform, Scale, mirror of bodies, the second direction and skipped instances of a Linear Pattern, the remaining plane modes, appearance and material, names and visibility.

### Links

Each feature document ends with the links that existing documents and `README.md` get when it is built; they are added then, since before that the existing documents describe what is built.

## History

The 22 feature documents were drafted, reviewed against the kernel and the earlier code base, and signed off on 2026-12-09 by the reviewing session on the user's instruction, each with its open points decided in its section "Open points".
