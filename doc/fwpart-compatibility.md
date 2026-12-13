# Opening part files of the earlier application

Status: plan, partly built. The feature documents it links are signed off; the table "Order of building" says which features are built, and the section "The import" what is built of opening an old file in the application.

## Goal

Every part file of the earlier application (`.fwpart`, format `formwerk-part`) opens in this application as a part of this kernel that builds the same bodies, and stays editable: its sketches keep their constraints and dimensions, its features their parameters and references, its variables their expressions. Users of the earlier application lose no part and no capability they relied on.

## Principle

**An old file is translated, feature by feature, into features of this kernel that do the same; it is never interpreted by a second implementation.** Where this kernel lacks a feature or an option the earlier application had, the feature is built in this kernel by its own rule, signed off first, and the translation maps onto it. The translator holds no geometry of its own.

The references of an old file name objects by the names of the earlier kernel, whose split and history suffixes (`F15.S.e2~1`, `F65.S.e9@F73.1~8`) follow its own order of computation and cannot be derived from the file. So the earlier kernel regenerates each file once and adds where its references resolved to, in space (the block `located`, described in the module documentation of the translator, `kernel/crates/fwpart/src/lib.rs`); the translator finds the objects of this kernel at those places.

## The import

What is built of opening an old file in the application, and the rules it follows. The translation itself is the crate `pm-fwpart` (`kernel/crates/fwpart`); its module documentation holds the table of the features it translates and the description of the block `located`.

### A located file

A file the earlier kernel has located says so: it carries the marker `located` with the `version` of what was added (1), and its `kind`, `part` or `assembly`, which the earlier code base writes by its own rule. A file as the earlier application saved it may lack the kind; an assembly is then told by its features, an inference that stays in the earlier code base. The same holds for every document embedded in an assembly. The kernel translates located files only: a file without the marker is refused as a whole (`Translation.NotLocated`), instead of being translated as far as its references happen not to matter.

The earlier kernel locates every feature of a file: those behind the rollback as the others, and a suppressed one aside, as if it ran, with its result dropped.

### How a file gets located

**The application carries the kernel of the earlier application and lets it locate the file when the user opens it.** The earlier kernel is frozen and built once as a WebAssembly module (`app/public/earlier/kernel.wasm`, checked in, with the commit and the command it was built from beside it; `app/scripts/build-earlier-kernel.mjs` builds it again from a checkout of the earlier repository). The page loads the module only when a file of the earlier application is opened that carries no marker, in a web worker of its own that ends with the file. It asks the module's service for `locate` with the document of the file, which regenerates the part once and answers the located document; that text goes to this kernel.

The locating does not depend on how this kernel runs: the page locates the file and then sends it, to the kernel as WebAssembly in its worker as to the native kernel behind the debug server or in the desktop app, whose webview runs the earlier kernel as the browser does ([desktop.md](desktop.md)). The kernel itself never loads the earlier one, and a file that reaches it without a marker is refused.

| The file the user chose | What happens |
|---|---|
| a file of this application, or a located file of the earlier one | goes to the kernel as it is |
| a file of the earlier application without the marker | the earlier kernel locates it, the busy badge says so and can cancel it; the located file goes to the kernel |
| one the earlier kernel does not take (no part or assembly of that application) | nothing opens; a notice says the earlier kernel does not take the file |
| the earlier kernel cannot be loaded, or stops while it works (a bug of the earlier kernel on that part) | nothing opens; a notice says so |
| the user cancels | nothing opens, without a notice |

The same holds wherever the user chooses a file: Open, and the file of a component of an assembly.

### Where a translation ends

**The translated part is the longest beginning of the old history that this kernel builds:** the features of the file in their order, up to the first that is not translated or that fails here. The reply that opens the file names that feature, the cause and how many features follow it.

| The old feature | In the part | The translation |
|---|---|---|
| is translated and builds | its features of the kernel | goes on |
| did nothing in the old part and is translated | its features of the kernel, suppressed | goes on |
| did nothing in the old part and is not translated | nothing; a note for developers | goes on |
| is not translated: the kernel has no counterpart for it or for one of its options, a reference of it does not resolve, or it does not have the form of the format | nothing | stops before it |
| is translated and one of its features of the kernel fails | its features up to the failed one, which stays in the tree as failed | stops at it |

A feature did nothing in the old part if it is suppressed there, or if the old regeneration failed it and a feature that is not suppressed follows it; a failed feature that none follows stays as it is, so that the part asks the kernel what the old part asked. The features behind the rollback of the file are translated as the others, and the part gets its rollback where the file has it.

Only what is wrong before any feature refuses the file as a whole: content that is no file of the earlier application, a file that is not located or located as another version, a part opened as an assembly or the reverse, and variables that mix quantities. An assembly is refused as a whole by what its own features lack (a mate, a pattern of components, an exploded offset of a lump: [assemblies.md](assemblies.md)); an embedded part whose translation stops does not refuse its assembly, the part is in the assembly as far as it went.

### What the user is told

The kernel sends codes, the UI words them (`error.Translation.…` and `notice.translationStopped.…` in the dictionaries).

| Situation | On the wire | The user reads |
|---|---|---|
| the file is refused as a whole | a refused request with `Translation.NotLocated`, `Translation.Malformed` or `Translation.Unsupported` | why the file does not open; the document stays as it was |
| a translation stopped | the reply of the part or the assembly carries `translated` with one stop per part: the cause `Translation.Unsupported`, `Translation.Unresolved`, `Translation.Malformed` or `Translation.Failed` with the position of the old feature in its file and the number of features behind it, the name the user gave the feature, and for a part inside an assembly its label | a notice per stop: where the translation ended, why, and how many features are not translated; a feature that failed also shows its own error in the tree |
| every feature is translated | `translated` without stops | nothing beyond the notice that the part opened |

What the translation met in detail (which option, which reference) is text for developers: it travels with the stop (`detail`) and with the notes of the translation, for the request log, and the command `pm-testing translate-fwpart` prints it.

### How a file opens

The file dialogs of Open and of the file of a component offer `.fwpart` beside the files of the application; the page lets the earlier kernel locate a file that is not located ([How a file gets located](#how-a-file-gets-located)). The requests that take the content of a file take a located old file in its place: `OpenPart`, `OpenAssembly`, and the file of a component of an assembly (inserting it, replacing a definition, updating one from the library). The session tells the format by the `format` of the file, translates, and holds the part or the assembly as it holds any other; saved, it is a file of this application. The UI tells an old assembly from an old part by the `kind` of the located file.

## Open points

### Prerequisites

1. ~~**The locator.**~~ Rebuilt in the earlier code base (branch `fwpart-locator` of the earlier repository: the module `fw_model::locate`, the message `locate` of its service, the command `fw-locate`), not merged there yet. It regenerates the document feature by feature and writes what the earlier kernel's own resolution gives; the module documentation of `fw_model::locate` holds the shape of every block. Open in it: where a pattern put its copies and the keys of the lumps of an exploded body are not located (the translation of patterns of components and of exploded views waits for them); references of a part edited in the context of an assembly get no `edge`; the solved radius of a sketch circle is not located, the translation takes the radius of the file. What it was asked for when it was lost: The tool of the earlier code base that writes the block `located` is lost: no file on disk carries one. It is rebuilt in the earlier code base. Besides the faces, sheets, sketch frames and points it wrote, the feature documents need from it: the placements of inserted parts, the elements, signs and held values of mates, the placements of pattern copies and the lumps of exploded keys ([assemblies.md](assemblies.md), [mates.md](mates.md)); the side a rib was built on and the directions of the chains of a thin feature (`located.ribs`, `located.chains`; [rib.md](rib.md), [thin-features.md](thin-features.md)); the curves of curve features (`located.curve`; [curve-features.md](curve-features.md)); the ends of a variable fillet ([fillet-variable.md](fillet-variable.md)); the corners of the net and the positions of the nodes of a Freeform ([freeform.md](freeform.md)); the direction a surface extrude went where the file does not tell its sign (`located.direction`: of curves without a `direction`, and of an Edge or the axis of a Face as its `direction`; [surface-features.md](surface-features.md#extrude-a-profile-of-curves-in-space)). Until it exists, the translation of every feature is tested on small old parts written in the tests, and the part tests on the files of the corpus do not run.
2. ~~**How a user's file gets its block `located`.**~~ Decided by the user (2026-12-13) and built: the application carries the earlier kernel as a module that is loaded when an old file is opened, checked in, and it works with the native kernel as with the kernel as WebAssembly ([How a file gets located](#how-a-file-gets-located)). The alternative was a last release of the earlier application that writes located files, with every user converting every file by hand while that application stays online. With the module the user loses no part without doing anything, and a file opened once is saved in the new format; the price is the old kernel shipped frozen, which nobody extends.
3. ~~**Sketch constraints.** The translator brings sketches as solved geometry without constraints and dimensions; it maps them onto the constraints of this kernel (each old constraint has a counterpart; `raddiff` gets one by [sketch-radius-difference.md](sketch-radius-difference.md)). The 168 dimension expressions of the corpus carry over with it ([variables.md](variables.md)).~~ Built: [fwpart-sketches.md](fwpart-sketches.md) holds the rule and the tables. Open there: what a sketch refers to in the model (converted entities, reference geometry, pierce relations) is fixed where it is and does not follow the model yet; a sketch turned against the axes of this kernel has no horizontal and vertical.
4. ~~**The translator in the product.** It moves from `pm-testing` into a crate of the product, reports codes for the i18n instead of English text, keeps a feature that fails in the tree as failed, and `OpenPart` recognises the old format.~~ Built: [The import](#the-import).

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
2. **Walkthroughs:** the rows 7, 13, 15, 16, 19 and 22 have none. The runner and the generator of the walkthroughs know their two catalogs by name; a runner that takes a catalog by one interface comes first.
3. **Translation:** besides what waits for the locator (prerequisite 1), the direction of an old surface extrusion translates for an axis, a line of a sketch and an Edge only ([surface-features.md](surface-features.md)).
4. **Decided while building without the user, to be confirmed:**
   - The rebuild of a curve corrects its parameters in three rounds, the number of the earlier application; the rounds bring a small part of what the correction could give, and carrying it to its end does not converge ([edit-curve.md](edit-curve.md), principle 2 and open point 2).
   - The index of names has no limit above which an object is left out, and copies 1.43 times the leaves of its maps per feature ([names.md](names.md)).
   - A side Face on a stretch of two curves is the merged side of both; a reference of the old form `Side(a, b)` on a region of a Face, saved before, is lost ([names.md](names.md)).
   - The full check finds Lanes of a Face that cross, at about 6.4 to 7.0 % of the time of the features against 3.5 to 4.6 % before (the bottom-up construction).
   - A coupling mate relates the motions from the poses its solve starts from and keeps no phase between solves ([mates.md](mates.md)).
   - A surface Extrude of curves without a sketch plane takes a chosen direction as given ([surface-features.md](surface-features.md)).
   - A translation that stops opens the part as far as it went, with a notice, instead of refusing the file ([Where a translation ends](#where-a-translation-ends)). Refusing would leave the user with nothing; the old file is untouched either way.
   - The user is told the kind of the cause of a stop and the feature; what exactly the kernel lacks (which option) stays text for developers. A code per option would be about 120 codes, each with a text in every language ([What the user is told](#what-the-user-is-told)).
   - Every feature of an old file is translated, also those behind its rollback and the suppressed ones; one that did nothing in the old part and is not translated is left out, and only developers are told. Before, both kinds were dropped.
   - A file that is not located is refused, also where its features name nothing that needs the block `located` ([A located file](#a-located-file)).
   - A sketch is translated with every condition its old solver held or not at all, and the translation ends before a sketch with a condition this kernel has no constraint for; a sketch never comes without some of its constraints ([fwpart-sketches.md](fwpart-sketches.md)).
   - What an old sketch refers to in the model is held where the old regeneration put it, by a Fix per point and a dimension per radius, until it becomes derivations that follow the model ([fwpart-sketches.md](fwpart-sketches.md#what-follows-the-model)).
   - `coincident` and `concentric` make two points one point, also the centres of two circles; the Concentric of this kernel is not used.
   - The place of the label of a dimension is not translated.
   - The point of a located face is the point of its interior farthest from its edges in space, which lies strictly inside it. For a face the two kernels build differently (a fill, a rebuilt surface) the middle is where they differ most: 20 files of the corpus end at "no face within" there, 11 of which get further with a point near the boundary, which in turn can lie on an edge. The locator keeps the point inside; the reach of the translation for such faces is open.
   - A face a feature names as a plane is the piece of that name in the plane the old kernel resolved it to (`planes`), and a vertex the one at its located point (`vertex`).
   - Not decided: a Freeform Face whose Edge held G1 meets an Edge held G0 at a corner misses the rule of continuity with few spans ([freeform.md](freeform.md), State of the implementation).

### Not yet designed

Options of the earlier application without a counterpart and without a document yet: the vertex chamfer, Extrude from a face, sweep guides (modes scale, stretch, turn), loft start and end conditions, tangency per guide and centre line, the fairings of the old fill (thin plate, minimum variation, minimum curvature, tension), Extend Surface with the shapes linear, soft and reflective and up to a surface, the mutual trim, a knit with its own tolerance, a cutting thicken, Cut With Surface, the plane tangent to a surface, the axis feature, the curve, fill and sketch-driven patterns, Delete Body keeping the bodies named, a mirror of a sheet onto its own image, Insert Part into a part and mates between the bodies of a part, the planes and axes of an assembly, the physical material of a part with its density (mass in the bill of materials), drawings, and the materials `pom` and `nylon`. Features this kernel has and the translator does not map yet: Helix, Hole, rotating Transform, Scale, mirror of bodies, the second direction and skipped instances of a Linear Pattern, the remaining plane modes, appearance and material, names and visibility.

### Links

Each feature document ends with the links that existing documents and `README.md` get when it is built; they are added then, since before that the existing documents describe what is built.

## History

The 22 feature documents were drafted, reviewed against the kernel and the earlier code base, and signed off on 2026-12-09 by the reviewing session on the user's instruction, each with its open points decided in its section "Open points".

Measured on 2026-12-13 with the rebuilt locator (branch `fwpart-locator` of the earlier repository) and the translator with the sketch constraints: of the 639 files of the corpus 635 are located; `pm-testing translate-fwpart` translates 280 of them to their end, 350 end at a feature (168 at one this kernel has no counterpart for, 51 at a reference that does not resolve, 131 at a feature of this kernel that fails), and 5 are assemblies, which the command does not take. The largest groups without a counterpart: a loft with guides, edge profiles or a centre line (33), the helix (33), the hole (19), a plane at an angle (17), a plane normal to the path of a sketch (9), trimming both surfaces (9). One file ends at a sketch constraint, the tangent of a line and a spline through points in a 3D sketch ([fwpart-sketches.md](fwpart-sketches.md)). The four files that are not located exceed ten minutes in the regeneration of the earlier kernel itself (one of them 634 s, of which 633.5 s in a fillet that fails).
