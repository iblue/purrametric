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

### The goal in work and how it is measured

The user set the goal on 2026-12-13: every `.fwpart` file of the corpus of the earlier application (the tracked files of its repository) and of the user's download folder that the earlier kernel builds loads here properly, with the full feature tree and sketches with constraints; features missing for that are built in this kernel; an old feature may become several features where they build the same body; all those parts build, and their volume is within a reasonable tolerance of the earlier kernel's.

`python3 tools/fwpart_compat.py` measures it. A file counts where the regeneration of the earlier kernel fails no feature; it is `ok` where its translation reaches its end with every feature built and the volume of the part (the area of its sheets, for a part without a solid) agrees with the earlier kernel's within 1 % (2 % for the sheets, whose area the earlier kernel gives by its display mesh). The earlier kernel's results are kept in a cache, since it takes up to half an hour for a file. The baseline on 2026-12-13: 262 of 464 files that count are `ok` (217 of 419 of the corpus, 45 of 45 of the download folder measured by then; 96 files were still to be measured by the earlier kernel).

The work is cut into packages, each built on its own branch and landed when the gate is green. A package owns the old features and failures named; its state is kept here.

| Package | What it owns | State |
|---|---|---|
| fields | every field of an old feature is read and judged, or the feature is unsupported (point 1 below) | in work |
| patterns | Geometry pattern in the kernel; old patterns and mirrors of features, of bodies and of patterns; the second direction and a negative spacing of a linear pattern | in work |
| planes | the old plane modes (at an angle, normal to the path of a sketch, through objects, tangent) and the old axis feature and axes | in work |
| loft | lofts with guides, edge profiles, a centre line, connectors, start and end conditions | in work |
| hole and extrude | the old hole; an extrude along a direction, from a face, of a 3D sketch, and the extrudes that fail here | in work |
| trims | trimming both surfaces, a trim whose tool does not divide, `flipTool` and `deleteTool`, Cut With Surface | built: the mutual trim as five features, `flipTool` and `deleteTool`, Cut With Surface as a feature of the kernel (kernel, file, session, protocol, UI) and its translation; 5 of its 17 files that count are `ok` (the tube of a thickened fill, a download with a mutual trim and the three parts cut with a surface), 6 go on to a Fillet that fails (`CannotExtend`, blends), and 6 end at a tool that does not divide. Open: `NotDividing` where the rim of the tool lies in a face of the target (the trim of a loft corner, 5 files of the download folder, and 4 of the corpus whose earlier regeneration fails a feature) or runs through a vertex and an edge of the target (1 bug report); both lie in the boolean (`loose_end`), not in the translation |
| fills | the fills that fail here (no domain, a ring that stands, continuity not met) and the fill of a dome at its pole | in work |
| blends | fillets and chamfers that fail here, the chamfer of three edges at a corner, the full round | in work |
| references | faces and edges that are not at their located point, a face the kernels divide differently (point 3 below) | built: a face over its interior, an edge between the faces found (decisions in point 4 of [Left open by the building](#left-open-by-the-building)); of the 23 files of the package that count, 6 are `ok` (4 by it: 269 to 273 of 498 against the cache of 2026-12-14), 12 get to a feature other packages own, and 5 still end at a reference that does not resolve, by a feature built otherwise before it (a chamfer; a fill held G3 to its band, 1.8 mm, a third of its depth, from the old one; a trim that leaves the old rim inside a face); the faces divided differently are designed (point 3 below), not built |
| knits and sheets | a Knit whose sheets lie apart, a mirror of a sheet onto its own image, Extend Surface with other shapes and ends | waiting |
| shells and drafts | Hollow, Thicken, Delete and Patch and Draft that fail here | waiting |
| pipe cut and dome | Pipe Cut and Dome by their documents | waiting |
| assemblies | mates, a failed insert, patterns of components, exploded lumps | waiting |
| differences | parts that build to their end with another volume, and parts that cannot be measured | waiting |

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
   - The point of a located face is the point of its interior farthest from its edges in space, which lies strictly inside it. A face of this kernel is at it within the reach (10⁻³ of the diagonal of the part, at least a micrometre) or, where the point lies over the interior of the face, within the reach and 0.2 times the depth of the point's foot in the face, its distance to the nearest edge of the face (the tangent of the angle by which two surfaces built differently for one face part from their common edges). Where the two kernels compute a surface by different methods, the faces part most at that point. Measured over the corpus and the download folder: the faces that are the old ones part by at most 0.07 of the depth where this kernel computes their surface by another method (fills 0.03 to 0.07, lofts 0.01 to 0.04, a twisted sweep 0.03) and by up to 0.13 where an earlier feature built them otherwise (a closed spline interpolated otherwise 0.07, freeform faces 0.10 and 0.13, a fillet 0.11); the nearest face that is not the old one lies at 0.31 of its depth, and any other face beside a located point passes it only beyond its edges. Before, only the reach, at which 20 files of the corpus ended.
   - An edge reference resolves to the nearest of the edges with as many faces as it names that lie within the reach of its point or, where every face it names is found at its points, between those faces, however far from the point: the earlier code base took the nearest of the edges between the faces of the names, and where the two kernels place an edge otherwise (the rim of a draft of fillet faces 0.86 off, the end of a fillet over a round) its faces still tell it. Before, only the edges within the reach.
   - A face a feature names as a plane is the piece of that name in the plane the old kernel resolved it to (`planes`), and a vertex the one at its located point (`vertex`).
   - An old helix is the Helix on the first circle of its sketch that is no construction geometry, as the old regeneration took it; its start angle is told in the frame this kernel gives the sketch (the old angle, its opposite where the old helix rose against the old normal, turned by the angle between the two x axes), so the number the user reads can differ from the old one, and an expression at a turned start angle makes the helix unsupported.
   - A feature is translated with every field it has, or not at all (point 1 of [What the measurement against the earlier kernel shows](#what-the-measurement-against-the-earlier-kernel-shows)). The fields that need no reading are listed once in the module `document` of the translator: `id`, `type`, `num` (the number of the default label), `name`, `located`, `visible`, `userHidden`, `seq` (the counter of the ids of a sketch) and `suppressed` (read for the whole history before any feature). A field the old feature did not read in the case at hand passes, marked as judged by the translation: the fields of another mode of a plane, the depth and point of an end of another kind and the second side of a symmetric or two-way extrusion, the offset of a start at the plane of the sketch, the `distance2` and `angle` of a chamfer of another type, the fields of a chamfer in a fillet (and the reverse), the `radii` of a constant fillet and the `radius` of a variable one, the fill options of a Delete Face that deletes or patches, the `merge` of a mirror of features, `imagesNamed` of a mirror whose seeds do not lie on their images, the `tolerance` of an Edit Curve by count and of a Freeform without `useTolerance`, `flipTool` of a trim that is not mutual and a stale `plane` or `surface` of a trim, `op` of a surface sweep or loft, `guideMode` of a sweep without guides, the second direction fields of a linear pattern without `dir2`. The check runs where a translation built its features; where a feature of the kernel fails, the failure ends the part as before.
   - The objects inside a feature that are checked field by field: `dir2`, `from`, `thin`, every edge reference, every curve reference (of a fill, a guide, an Edit Curve, a surface extrude, the path of a sweep), the `direction` of an extrude or Freeform and the axis of a pattern. Plane, point and body references, the contents of a sketch (held by its own rule, [fwpart-sketches.md](fwpart-sketches.md)) and the entries of an Edit Curve and a Freeform are read whole by their readers.
   - Not decided: the `fairing` of a fill and of the fills of a Delete Face is judged and, as before, every fairing is translated as meowNURBS. The thin plate (which the old fill built where the file names none), the minimum curvature and the minimum variation (with its `tension`) build other surfaces, which this kernel does not; by the rule they would make the feature unsupported. Measured with that refusal: 7 files that count and are `ok` stop (5 of the corpus, 2 of the download folder; one agreed to 10⁻¹¹ because its fills close planar holes, where every fairing gives the plane), 2 `ok` files that do not count as well, and the fill is where 30 more files that already stopped stop first. The refusal is the user's to take.
   - An old chamfer takes its `propagate` as the old fillet does (the old blend read it for both); before, every chamfer propagated.
   - A sweep along guides, a loft with connectors (a number among `connectors`) or with a condition at an end (`startNormal`, `startTangent`, `endNormal`, `endTangent`), and a pattern of bodies (a non-empty `bodies`) are unsupported; a loft whose guides are curve references (objects) is a loft with guides, which the test of guides as names had passed.
   - A mutual trim of the earlier application is five features of this kernel, a copy of the sheet in place, Trim Surface of the sheet at the tool, Trim Surface of the tool at the copy, Delete Body of the copy and a Knit, instead of an option of Trim Surface ([surface-features.md](surface-features.md#trim-surface)). Where one sheet does not divide the other, the old trim left that sheet whole and joined the two where they met; here the translation ends at that Trim Surface.
   - The side of an old sheet is compared at the face nearest to each located point among the bodies the sheet's key became, not at the face that lies at the point: the key says which sheet, the point only where to compare. On a face the two kernels build differently (a fill) the point can lie farther from the face of this kernel than the reach of a located face.
   - Cut With Surface is a feature of this kernel of its own, which shares its steps with Trim Surface ([surface-features.md](surface-features.md#cut-with-surface)); the earlier application's fallback for a sheet that does not divide the solid (the sheet thickened far to the removed side and subtracted) is not built, the translation ends there with `NotDividing`.
   - The `deleteTool` of an old trim at a plane deletes nothing: a plane is no body, and the earlier application only dropped the plane from later references.
   - Not decided: a Freeform Face whose Edge held G1 meets an Edge held G0 at a corner misses the rule of continuity with few spans ([freeform.md](freeform.md), State of the implementation).

### What the measurement against the earlier kernel shows

Every file of the corpus and of the user's download folder was located by the module the application ships and translated, and the bodies of every part that translates to its end were compared with those the earlier kernel builds of the file: volume, area and centroid of the solid, area of the sheets (`pm-testing translate-fwpart --measure` against the mass properties of the earlier kernel). The numbers stand under [History](#history). **The goal is not reached:** less than half of the files open as the part they were. What stands between, by what it is:

1. ~~**A feature is translated with every field it has, or not at all.**~~ Built: the reading of an old feature records the fields its translation reads, of the feature and of the objects in it read field by field; after the translation a field with a value that was not read makes the feature unsupported, naming the field; the fields that say nothing about what a feature builds are listed once; every translation judges the fields of its type (the module documentation of the translator, and the decisions under [Left open by the building](#left-open-by-the-building)). Measured after it: no file of either set stops at an unread field; the goal stays at 262 files; the sweep with guides (`p15-horn-sweep-guides`, 43 % more volume) stops at its sweep, and a loft with connectors stops in 3 files that stopped at a later feature before. What it was before: each translation tested the fields somebody thought of, and a field nobody tested was dropped without a word (a sweep its `guides`, a loft its `connectors`, a trim its `flipTool`, a full round its `side1`, `center` and `side2`).
2. **The patterns of the earlier application are Geometry patterns, which this kernel has not built.** The earlier application copied the tools its seed features had built, applied the copies with the operation of each seed and replayed the blends among the seeds on them; a pattern or a mirror as a seed stood for its seeds and all their copies. This kernel regenerates the seed features in every instance ([pattern.md](pattern.md), section 8); its Geometry pattern (section 9 there) is designed and not built. The translation maps an old pattern of features onto a pattern of features that solves anew, which is the same part only where every input of the seed features moves with the instance. Where one does not, the part differs without a word: the mirror of a sweep along a helix sweeps the mirrored profile along the helix where it lies, and the part has 1 % more volume than the old one (1 file of the corpus). And a pattern among the seeds that takes features as its own seed has nothing that moves and is refused (`NotPatternable`): 21 files of the download folder (a helical sweep, patterned and then mirrored, in 18 versions, and three mirrors of mirrors) and 5 of the corpus end there. To build: Geometry pattern as section 9 describes it, extended there by a pattern among the seeds (its tools are those of its seeds and their copies) and by the blends among the seeds, which the earlier application replayed and section 9 refuses; the translation then maps every old pattern of features onto it.
3. **A face the two kernels divide differently (designed, not built).** The block `located` gives one interior point per piece of a face of the old part, and the translation takes the face of this kernel at that point. Where this kernel has one face and the earlier kernel had several pieces (the side of a twisted sweep: six pieces there, one face here), a feature that named some of the pieces takes the whole face: a Delete Face of five of the six pieces deletes the side, and the sheet the old part kept is gone. 6 files of the corpus and 1 of the download folder end at the feature after it ("no surface F4"); the old regeneration of each of them fails that feature or a later one, so none counts. The reverse, one old piece over several faces here (a seam this kernel puts where the earlier one has none), leaves faces out. The translation can tell neither from one point per piece.

   The rule: a feature that names pieces acts on the region of the old part they cover together. Its boundary is made of the old edges between a piece it names and one it does not (or the rim of a sheet). The faces of this kernel it takes are those inside that boundary, reached from the faces at the points of the named pieces without crossing it; and the region is a set of faces here only where the boundary runs along edges here. For that the locator adds, per feature that names faces, `boundary`: those old edges, each as points along it whose chords stay within the tolerance of the edge. The translation then:

   | The boundary against the faces of this kernel | What the feature takes |
   |---|---|
   | runs along edges here (each boundary point within the reach of an edge here, which is then on the boundary) | the faces at the points of the named pieces and every face reached from them across an edge that is not on the boundary: one piece per face, several named pieces on one face here, and one piece over several faces here alike |
   | passes through the interior of a face here (a boundary point over its interior deeper than the reach) | that face is divided otherwise: it is split along the boundary first (Split Line, with the boundary as curves on the face), and then the row above applies; until that split is built, the feature is unsupported |

   Cost: the locator writes the points of the boundary edges of each feature that names faces; the translation projects each boundary point onto the faces near it and walks the faces of the region once. Rejected: the area of each piece, which tells a face divided otherwise (a face here larger than the named pieces on it, or a piece larger than its face here) but neither which faces make up a piece nor where to split. To build: the boundary in the locator (with a cache renewal of every file), the walk and the check in the translation, then the split.
4. **What a feature builds differs between the kernels.** Of the parts that translate to their end and whose old part had no error, 19 of the corpus and 1 of the download folder measure differently. About half are fills and freeform faces, whose surfaces the two kernels compute by different methods (under 1.1 % of the volume, with two outliers of 10 % and 15 %). The others: a chamfer of three edges that meet at a corner (this kernel removes d³/12 more per corner than the earlier one), single fillets, chamfers and drafts (0.2 % to 2.2 %), the sweep with guides of point 1 and the mirror of a helical sweep of point 2. Each of the others is to be decided: a bug of this kernel, a bug of the earlier one, or a difference that is accepted.
5. **Bugs of this kernel that the old parts find.** 10 files of the corpus and 1 of the download folder end at a feature that stops with an internal error (the imprint of a blend, the classification in a Boolean of a Hollow, the fit of a closed curve in a fill, the regeneration); the tessellation stops with a bug on 3 parts that translate to their end, and the area of 2 does not converge. They are the fillets through the poles and along the sections of a sphere, the Hollow of walls that meet (the old tutorial part among them) and the fill of a dome at its pole.
6. **The time of locating.** Locating costs one regeneration by the earlier kernel, on one thread of the page: under a second for most files, 3 to 26 minutes for 16 files of the download folder (most of them a helical sweep, patterned, mirrored and filleted; measured while other work ran on the machine; the plain regeneration of two of them took the earlier kernel 5 and 24 minutes), and more than ten minutes for 4 files of the corpus even natively. The busy badge shows it and can cancel it; the earlier kernel is frozen.
7. **Assemblies.** 4 of the 5 assemblies of the corpus are refused as a whole: two for their mates, whose translation is not built (the locator now writes what it needs), two because the old regeneration failed their first insert, which then has no placement. The table of the translation gives a failed insert a suppressed component; the file is refused as malformed instead, which is a bug of the translation.

### Not yet designed

Options of the earlier application without a counterpart and without a document yet: the vertex chamfer, Extrude from a face, sweep guides (modes scale, stretch, turn), loft start and end conditions, tangency per guide and centre line, the fairings of the old fill (thin plate, minimum variation, minimum curvature, tension), Extend Surface with the shapes linear, soft and reflective and up to a surface, the mutual trim, a knit with its own tolerance, a cutting thicken, Cut With Surface, the plane tangent to a surface, the axis feature, the curve, fill and sketch-driven patterns, Delete Body keeping the bodies named, a mirror of a sheet onto its own image, Insert Part into a part and mates between the bodies of a part, the planes and axes of an assembly, the physical material of a part with its density (mass in the bill of materials), drawings, and the materials `pom` and `nylon`. Features this kernel has and the translator does not map yet: Hole, rotating Transform, Scale, mirror of bodies, the second direction and skipped instances of a Linear Pattern, the remaining plane modes, appearance and material, names and visibility.

### Links

Each feature document ends with the links that existing documents and `README.md` get when it is built; they are added then, since before that the existing documents describe what is built.

## History

The 22 feature documents were drafted, reviewed against the kernel and the earlier code base, and signed off on 2026-12-09 by the reviewing session on the user's instruction, each with its open points decided in its section "Open points".

Measured on 2026-12-13 with the module the application ships (the earlier kernel, its branch `fwpart-locator`) and the translation with the sketch constraints and the helix; a part counts as the old one where volume and area agree within 0.1 % (most agree within 10⁻⁸).

| | Corpus | Download folder |
|---|---|---|
| Files | 639 | 152 |
| Located | 635; 4 exceed ten minutes in the regeneration of the earlier kernel | 152; 16 of them after 3 to 26 minutes |
| Parts that translate to their end | 298 of 630 | 60 of 152 |
| of these: the bodies of the old part | 229 | 50 |
| of these: other bodies, where the earlier kernel had failed a feature that this kernel builds | 45 | 9 |
| of these: other bodies, although the earlier kernel built everything | 19 | 1 |
| of these: not measurable (a bug of the tessellation, an area that does not converge) | 5 | 0 |
| Parts that end at their last feature, which the earlier kernel had failed as well | 58 | 18 |
| Parts that end at a feature the old part had | 274 | 74 |
| of these: no counterpart | 137 | 26 |
| of these: a feature of this kernel fails | 99 | 42 |
| of these: a reference does not resolve | 34 | 5 |
| of these: a bug of this kernel | 4 | 1 |
| Assemblies | 5: one opens with its two parts ended early, 4 are refused | none |

The largest groups that end a translation in the corpus: a loft with guides, edge profiles or a centre line (33), the hole (20), a plane at an angle (19), a face of a fill or a rebuilt surface that is not at its located point (19), a Knit whose sheets lie apart (12), a fill without a domain (10), a plane normal to the path of a sketch (9), a fillet onto a surface the blend does not take (9), trimming both surfaces (9), an extrude along a direction (8). In the download folder: a mirror of a pattern (21), trimming both surfaces (11), a trim whose tool does not divide (5), a Knit whose sheets lie apart (5), a loft with guides (4), a mirror of a sheet onto its own image (4). One file of the corpus ends at a sketch constraint, the tangent of a line and a spline through points in a 3D sketch ([fwpart-sketches.md](fwpart-sketches.md)).

Before the helix was translated, 280 parts of the corpus translated to their end; 16 of the 18 the helix added have the bodies of the old part within 10⁻⁸.
