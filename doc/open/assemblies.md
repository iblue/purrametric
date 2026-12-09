# Assemblies: documents of placed parts

Status: draft, not signed off.

This document specifies the assembly document: what an assembly holds (definitions, components, mates, patterns, mirrors, exploded views), how a component is placed and named, how a reference reaches a face of a part placed many times, where the new code lives in the layer order, what the session, the protocol and the UI add, how an assembly is stored, what it costs for hundreds of components, and how the assemblies of the earlier application are translated. How components are placed by mates is in [mates.md](mates.md); which bodies overlap is in [interference.md](interference.md). How the code is documented is in [writing-docs.md](../writing-docs.md).

## Goal

1. **Compatibility.** Users of the earlier application open their assemblies with this kernel and get the same thing: the same components at the same places, every mate holding as it held, the same degrees of freedom, the same exploded view and the same bill of materials. The corpus of the earlier application has five assemblies (`tests/real-parts` of the earlier code base): `flange-coupling-assembly` (4 inserted parts, 8 mates, 1 circular pattern), `nema17-stepper-motor` (10, 22, 2, an exploded view of 20 offsets), `nema17-gearmotor` (23 inserted parts, one of them the stepper motor as a nested assembly; 51 mates with two gears and a lock; an exploded view of 45 offsets), `js-joystick` (100 inserted parts, 162 mates with gear and screw, 4 circular patterns, mates to the base planes) and `hair-dryer-housing` (2 inserted parts, no mates). The mate kinds used: concentric 101, coincident 67, lock 53, distance 26, parallel 7, width 5, gear 3, angle 2 (one with limits), screw 1.
2. **A kernel on the level of a commercial one.** Assemblies of hundreds of components, a part used twenty times regenerated once, sub-assemblies nested to any depth, mates solved by one rule whatever their order, dragging a mechanism at interactive speed, and a file that opens without anything outside it.

What exists: a part (`pm_features::Part`, a linear list of features with cached states, O(1) to clone), its final state (`State`: the World, the bodies, the names), references by name (`FeaturesReference::resolve`), rigid copies of bodies across Worlds (`World::copy_body_from`, `World::transform_body`), the instance motions of a pattern (`PatternLayout`, private in `PatternFeature::instances`), the solvers of `pm-numerics` (`GaussNewton`, `Matrix::blocks`, QR with null space) and mass properties (`MassProperties`). The earlier application copied the geometry of every inserted part into one part body and moved its faces; that is not taken over (see the principle).

## Principle

**An assembly is a set of occurrences of definitions, each placed by a rigid motion. Nothing in an assembly changes a definition, and nothing in a definition depends on an assembly.**

1. **Definition.** A definition is a part or an assembly. Its geometry is the final state of the part (all its features, independent of the position of its rollback bar, which is an editing state) or, for an assembly, its occurrences. It is regenerated once, however often and wherever it is placed; its geometry is shared by all its occurrences and never copied into the assembly.
2. **Component and occurrence.** A component is one use of a definition in an assembly, with a pose: a rigid motion (proper rotation and translation, never a reflection or a scale) from the coordinates of the definition into those of the assembly. An occurrence is a path of components from the top assembly down to one component; its pose is the composition of the poses along the path, outermost last.
3. **One source per pose.** A component's pose is either stored and known (a fixed component, a component inside a rigid sub-assembly), or the unknown of the mate solve that starts from the stored pose ([mates.md](mates.md)), or a function of other poses (an instance of a component pattern, a mirrored component). There is no fourth source: a component is not moved by the order of anything.
4. **References through occurrences.** A reference to geometry of a component is the occurrence path plus a reference (`pm_naming::Reference`, kind and name) in the final state of the definition at its end. It is resolved in the definition, as a part resolves its own references, and the element it yields is carried into the assembly by the pose of the occurrence. A definition's names are not changed by its use: which instance an object belongs to lives in the path, not in the name.
5. **In-context values.** What a part takes from the assembly around it (a plane on a face of another component, the edges of another component converted into a sketch) enters the part as a value (a frame, a fixed plane, a fixed curve), never as a reference. The assembly records where the value came from and refreshes it only when the user asks or while the part is edited in context.

### Cases: what places a component

| Component | Definition | Pose | In the solve |
|---|---|---|---|
| Placed | part or assembly | stored, then solved | unknown: 6 numbers |
| Fixed | part or assembly | stored | known |
| Instance of a component pattern | that of its seed | pattern motion ∘ pose of the seed (the motion in the assembly, from the pattern's direction or axis at the current poses) | function of the seed's pose and of the pose of the occurrence that carries the direction or axis |
| Mirrored component | the mirror image of the seed's definition (a derived definition) | reflection in the plane ∘ pose of the seed ∘ reflection of the derived definition: a proper motion | function of the seed's pose and of the plane's occurrence |
| Component inside a rigid sub-assembly | any | stored in the sub-assembly; the sub-assembly's pose composed after it | known relative to the sub-assembly |
| Component inside a flexible sub-assembly | any | as in its own assembly, but solved with the parent | open point 1 |
| Suppressed | any | none | absent; its mates are suppressed with it |
| Component of an empty definition (a new component before its first feature) | a part without bodies | stored | as placed or fixed; a reference to it fails `Lost` |

### Cases: where a definition comes from

| Definition | Content in the assembly file | Updated |
|---|---|---|
| Embedded | the part file or assembly file, in full | by editing it in context or opening it in its own window of the session |
| From the library | the same, plus its source (the library name and the hash of the content it was taken from) | only by the explicit command Update from Library, which replaces the content; the UI marks a definition whose library entry has another hash |
| Derived mirror | none: the reflection of another definition | follows its original |

An assembly file is complete in itself: it opens identically whatever the library holds (open point 2).

## Definition

### Data (`pm-assembly`)

```text
Assembly
  definitions: Vec<Definition>            index = DefinitionId; at most one per distinct content
  components:  Vec<Component>             in the order of insertion; the order is that of the tree, not of the solve
  mates:       Vec<Mate>                  a set; its order is only that of the tree (mates.md)
  patterns:    Vec<ComponentPattern>
  mirrors:     Vec<ComponentMirror>
  explodes:    Vec<ExplodedView>
  base:        visibility of the base planes, base axes and origin
  counters:    NameCounters (Component, Mate, ComponentPattern, ComponentMirror, ExplodedView, ExplodeStep)
  instances:   Vec<u32> per DefinitionId, the next instance number

Definition
  content:  Part(Part) | Assembly(Arc<Assembly>) | Mirror { of: DefinitionId, plane: BasePlane of the definition }
  label:    String                        the name the user gave the part, shown as typed (user data, not i18n)
  source:   Option<Source { library: String, hash: u64 }>
  rigid:    bool                          for an assembly: placed as one rigid body (true) or flexible (open point 1)

Component
  name:       Name                        Name::numbered(None, Token::Component, n); never reused
  definition: DefinitionId
  instance:   u32                         the <k> of "Label<k>"; per definition, never reused
  pose:       Pose                        rigid and proper; the start of every solve
  fixed, suppressed, hidden: bool
  appearance: Option<Appearance>          a look that overrides the definition's

OccurrencePath  = Vec<Name>               component names from the top assembly down, at least one
OccurrenceReference { path: OccurrencePath, reference: Reference }
                                          an empty `reference` names the occurrence as a whole
```

`Pose` is a `pm_numerics::Transform` with the invariant: rigid (`is_rigid`) and not a mirror (`!is_mirror`); established by `Pose::new`, which asserts both, and kept by `Pose::then` and `Pose::inverse`. Translation in mm, within `MODEL_EXTENT`.

`ComponentPattern { name, seeds: Vec<OccurrencePath of a top-level component>, layout: PatternLayout, direction or axis as OccurrenceReference or BaseAxis, skipped: Vec<(u32, u32)> }`: its instances are derived components named `Name::created(pattern, Copy, [seed, instance (i, j)])` by the constructor `copies::image` uses for copies of faces, so that a reference to an instance survives a change of the count. `ComponentMirror { name, seeds, plane: OccurrenceReference or BasePlane }` likewise with one instance per seed.

`ExplodedView { name, steps: Vec<ExplodeStep> }`, `ExplodeStep { name, moved: Vec<(OccurrencePath, Option<Reference of a body>)>, motion: Translate { direction, distance } | Rotate { axis, angle } | Spread { factor } }` (section Exploded views).

### Parameters

| Parameter | Range | Unit |
|---|---|---|
| Pose translation | each coordinate within ±`MODEL_EXTENT` | mm |
| Pose rotation | a proper rotation | — |
| Instance number | ≥ 1 | — |
| Explode distance | any finite length; 0 moves nothing | mm |
| Explode angle | any finite angle | rad |
| Spread factor | > 0 | — |

### Names

Every new kind of object draws a number from the assembly's own counters, as features do in a part (`Part::new_feature_name`). New tokens, appended after the last one (`FaceCap` = 96; the coordinator assigns the values): `Component`, `Mate`, `ComponentLinearPattern`, `ComponentCircularPattern`, `ComponentMirror`, `ExplodedView`, `ExplodeStep`, `MirroredDefinition`. One token `Mate` for every kind of mate, so that a mate keeps its name when its kind is edited ([mates.md](mates.md)).

The tree shows a component as its definition's label and its instance, `Shaft<2>`, as the earlier application does. The instance number is stored, not counted: deleting `Shaft<1>` does not rename `Shaft<2>` (open point 3).

A name is meaningful only within its definition: the same name in two definitions names two objects. On the wire an object of an assembly is the pair (occurrence path as `NameId`s of components, `NameId` of the object in its definition); the session's `NameTable` interns names as values, so the same value in two definitions has one id, and the path tells them apart.

### References

`OccurrenceReference::resolve(assembly, need)`:

1. Walk the path: each name must be a component of the assembly at its level (else `Reference.Lost` with the path up to the missing name); a suppressed component on the way makes the reference suppressed, not lost.
2. Resolve `reference` in the final state of the definition at the end with `FeaturesReference::resolve(state, need)`: `Lost`, `Ambiguous`, `WrongKind`, `Unclear` and `NotSingle` are those of the part (`ReferenceError`).
3. Compose the pose of the occurrence; the caller moves what it takes from the resolved entity (a point, a direction, an element of [mates.md](mates.md)) by it. Geometry is never copied for a reference.

A reference to an instance of a component pattern ends in that instance's name; one to a mirrored component resolves in the derived definition, whose names are those of the original under `MirroredDefinition`, as `Copy` names the faces of a mirrored body.

### File

An assembly file is JSON, `{"format": "purrametric-assembly", "version": 1, …}`, with `deny_unknown_fields` like the part file:

```text
{ "format": "purrametric-assembly", "version": 1,
  "names":       [node, …]          the assembly's own names, as in a part file
  "counters":    [{kind, next}]
  "definitions": [{ "label", "source"?, "rigid"?, "part": <part file> | "assembly": <assembly file>
                    | "mirror": {"of", "plane"} }, …]
  "components":  [{ "name", "definition", "instance", "pose": {"origin", "x", "y"}, "fixed"?, "suppressed"?,
                    "hidden"?, "appearance"? }, …]
  "mates":       [mate, …]           mates.md
  "patterns", "mirrors", "explodes": […]
  "instances":   [next instance per definition]
  "base":        {…} }
```

A definition's content is a complete part file (or assembly file) of its own, with its own name table; it is the same text the part would have on its own, so that a part leaves an assembly as a file without conversion. The pose stores the origin and the x and y axes as exact `f64` (z = x × y); reading checks orthonormality within `ANGULAR_RESOLUTION` and rejects the file otherwise (`File.PoseNotRigid`), it does not orthonormalize: a file is read as it was written.

Identical definitions are stored once: two components of the same content share one definition. Two contents are the same if their canonical bytes (the file as this kernel writes it) are equal; the hash of the source is of those bytes.

## Algorithm

### Opening an assembly

1. Read the file; build the definitions bottom up (a nested assembly before the assembly that uses it). Each part definition is regenerated as a part (`Part::restore`), all definitions in parallel on the pool; a derived mirror after its original. The result per definition: its final `State` and, for the views, its tessellation.
2. Resolve every mate's references to elements in the coordinates of their definitions ([mates.md](mates.md)); cached per definition revision.
3. Solve the mates from the stored poses. A file written by this kernel stores solved poses, so the solve finds every mate holding and moves nothing ("for a start that is solved and equal to anchor, nothing moves", `GaussNewton::solve`); it only analyses the degrees of freedom.
4. Derive the poses of pattern instances and mirrored components.

### Changing an assembly

Every request makes a new assembly (an O(1) clone: definitions behind `Arc`) and a step of the session's history, as a part does. A change to a definition (editing it in context) regenerates that definition from the changed feature on, as a part does; the solve then re-resolves only the mates that reference occurrences of that definition. A change to a mate, a component or a pose solves again from the stored poses. The solved poses are stored in the new step: they are the start of the next solve.

### Patterns and mirrors of components

The instance motions M(i, j) of a component pattern are those of the feature pattern (`PatternLayout`), computed by one function: the private `PatternFeature::instances` becomes public as a method of `PatternLayout` that takes the resolved directions or axes and returns the motions, and the feature and the component pattern both call it (DRY; [pattern.md](../pattern.md)). The pose of instance (i, j) of seed s is M(i, j) ∘ P(s). The direction or axis is resolved at the current poses of its occurrence, so an instance moves with the seed and with the component that carries the axis. In the solve, the pose of an instance is a function of those poses: a mate on an instance is an equation on the seed's (and the axis carrier's) unknowns by the chain rule ([mates.md](mates.md), open point 7 there).

A mirrored component of seed s across the plane Π (a reflection S in the assembly) is an occurrence of the derived definition D′ = S₀(D), the mirror image of the seed's definition D across a base plane Π₀ of D (reflection S₀; the plane of D chosen most nearly parallel to Π under the seed's pose, so that the derived part looks as the user expects in its own window). Its pose is P′ = S ∘ P(s) ∘ S₀, a product of two reflections and a rigid motion, hence proper. D′ is built by mirroring every body of D (the operation of the feature Mirror, which keeps the parametrization of every surface and is checked for handedness, [pattern.md](../pattern.md) section 17); it is one definition however many components mirror D across planes of the same orientation.

### Exploded views

An exploded view changes only what is shown; it never changes poses or mates. Its steps apply in order: the shown pose of an occurrence is its solved pose followed by the motions of the steps that move it or an occurrence above it on its path, in step order. A step that names a body of an occurrence moves only that body (as the earlier application moved single lumps). The motion of `Spread { factor }` moves each named occurrence by factor × (centre of its box − centre of the box of all named occurrences), the boxes taken in the shown poses before the step; it is the earlier application's automatic explode, computed when shown, not frozen. Dragging an occurrence in the explode mode adds or edits a `Translate` step; the gizmo's rotation snaps to 45° in the UI only (a screen convenience), and the kernel stores the angle it receives.

### Bill of materials

The quantity of a definition is the number of its occurrences that are not suppressed, counted through the nesting according to the chosen structure:

| Structure | Rows | Quantity |
|---|---|---|
| Top level | each definition used directly by the top assembly (sub-assemblies as one row) | occurrences at the top level |
| Parts only | each part definition anywhere | occurrences of the part through all levels (a part in a sub-assembly used 3 times, inside it twice: 6) |
| Indented | the tree of definitions | per level, occurrences in the parent |

Derived mirror definitions are rows of their own ("opposite hand"). Columns: item number, label, quantity, volume (the part's solids, `MassProperties`), and mass and material once a part has a physical material (the kernel has none yet; open point 6). The earlier application counted bodies of the innermost part and so listed a part of two lumps with twice its quantity; counting occurrences is what every BOM means, and the difference appears only for parts of several bodies. The CSV export (semicolons, as before) is written by the UI from the rows the kernel sends; the header texts come from the i18n.

### Editing a part in context

`EditInContext { path }` makes the definition at the end of the path the active part of the session: every request of a part session (features, sketches, rollback, undo inside the edit) applies to it. The views show the assembly with the edited occurrence's frame as the frame of the part: every other occurrence is shown under P(edited)⁻¹ ∘ P(other), translucent; the part's own geometry is in its own coordinates, as it would be in its own window.

A selection of geometry of another occurrence in a part request becomes a value, by the one rule of the principle:

| Selection in context | Becomes in the part | Recorded link |
|---|---|---|
| A planar face as the plane of a sketch or construction plane | a fixed plane: the frame of the face's plane in the part's coordinates | (part feature, occurrence reference) |
| Edges or curves converted into a sketch | fixed curves (`FixedCurveEntity`) in the sketch's coordinates | (sketch entity, occurrence reference) |
| A point or vertex | a fixed point of the sketch | likewise |
| A face as the end of an extrude ("up to face") | a fixed surface: a copy of the face's surface under the motion, held by the feature as a value (open point 9) | likewise |

The links live in the assembly, per definition: `InContextLink { definition, entity: Reference in the part, source: OccurrenceReference, edited_from: OccurrencePath }`. `UpdateInContext { definition }` evaluates each source at the current poses, transforms it into the frame of the occurrence it was edited from, and writes the new value into the part as one edit (a new revision of the definition that every occurrence shares). A source that no longer resolves is reported (`InContext.Lost`) and its value stays. A definition used by several components shares the edit, as in the earlier application, where every instance with identical content took it.

### New component

`NewComponent { pose }` adds an embedded empty part as a new definition (label from the UI, e.g. the i18n's default name and a number) and a component of it at the pose given (identity by default), then enters `EditInContext` on it. Recommended: the new component is fixed, so that the geometry the user draws in context stays where it was drawn (open point 4; the earlier application left it free).

### Where the code lives

A new crate `pm-assembly` (`kernel/crates/assembly`) holds the assembly, its references, its file types (the serde of the definitions' contents is that of `pm-api`'s part file, so the part file module moves to where both can use it, or `pm-assembly` defines a trait the api implements; decided when built, without a second implementation of the part file), the mate solve ([mates.md](mates.md)), patterns, mirrors, exploded views and the BOM. It sits above `features` and below `api`:

```toml
testing  = [ …, "assembly", … ]
api      = [ "protocol", "assembly", "features", … ]
assembly = [
  "features", "exchange", "operations", "analysis", "face-algorithms", "oriented-geometry", "topology",
  "geometric-algorithms", "geometry", "numerics", "naming", "errors", "trace", "cache", "arena",
]
```

`protocol` stays without dependencies: it gains plain types for assemblies (below). The interference function is in `pm-operations` because parts use it too ([interference.md](interference.md)). New functions in lower crates, each where its type lives: the exponential map of a rotation vector and its Jacobian (`pm-numerics`, [mates.md](mates.md)), the public instance motions of `PatternLayout` (`pm-features`), `MassProperties::transformed` under a rigid motion (`pm-analysis`; the BOM and the mass properties of an assembly need the properties of a body in the assembly's frame without moving it).

### Session

`SessionState` holds a document: a part (as now) or an assembly (`AssemblyHistory`: steps of `Assembly`, each an O(1) clone, with the failure of the step). One session per open document; editing in context is a mode of the assembly's session, and its part edits are steps of the assembly's history, so undo crosses the edit as the user expects.

Views: a part document sends `ModelView`s as now. An assembly sends an `AssemblyView`:

```text
AssemblyView
  definitions: [{ id, revision, bodies: [BodyView] }]     only those whose revision the UI does not have
  occurrences: [{ path: [NameId], definition, pose: [f64; 12], state, hidden, look }]
  base: [BasePlaneView]
```

The meshes of a definition are sent once per revision and drawn once per occurrence under its pose; a drag sends only `occurrences`. `state` is the solve's state of the component (fixed, fully defined, degrees of freedom left, conflicting; [mates.md](mates.md)).

### Protocol requests

| Request | Effect |
|---|---|
| `NewAssembly`, `OpenAssembly { bytes }`, `SaveAssembly` | as for parts |
| `InsertComponent { definition: Bytes(part or assembly file, label, source) or Existing(DefinitionId), pose }` | adds a component; an identical content reuses its definition |
| `NewComponent { pose }` | section New component |
| `SetComponent { path, fixed?, suppressed?, hidden?, appearance? }` | |
| `DeleteComponents { paths, with_mates }` | mates that reference a deleted component are deleted with it, or kept and reported `Lost` |
| `ReplaceDefinition { component, definition }` | references are resolved again by name in the new definition; the lost ones are reported |
| `MoveComponent { path, pose }` | solves with the component anchored at the pose ([mates.md](mates.md), Drag) |
| `Drag { path, grab, target }`, `EndDrag` | [mates.md](mates.md) |
| `AddMate`, `EditMate`, `DeleteMates`, `SuppressMate`, `PreviewMate` | [mates.md](mates.md) |
| `AddComponentPattern`, `AddComponentMirror` and their edits | |
| `AddExplodedView`, `EditExplodeStep`, `ShowExploded { view or none }` | |
| `Bom { structure }` | rows (definition, label, quantity, volume, mass) |
| `Interference { scope, options }` | [interference.md](interference.md) |
| `EditInContext { path }`, `ExitInContext`, `UpdateInContext { definition }` | |
| `UpdateFromLibrary { definition, bytes, hash }` | replaces the content; references resolved again |
| `ExportDefinition { definition }` | the part file or assembly file of a definition, e.g. to put it into the library |

## Contracts

`AssemblyError`, codes with data, no text:

| Code | Data | When |
|---|---|---|
| `File.Format`, `File.Version` | — | not an assembly file, or a newer version |
| `File.PoseNotRigid` | component | a stored pose not rigid and proper within `ANGULAR_RESOLUTION` |
| `File.DefinitionCycle` | definitions | an assembly that contains itself |
| `Reference.Lost`, `.Ambiguous`, `.WrongKind`, … | path, name | from `OccurrenceReference::resolve` (above) |
| `Definition.Failed` | definition, its first failing feature | a part definition whose regeneration failed: the component shows what it builds, the tree marks it (a warning, not an error of the assembly) |
| `Pattern.*` | pattern, the error of `PatternLayout` | a component pattern's direction or axis does not resolve or does not fit |
| `Mirror.PlaneLost` | mirror | its plane does not resolve |
| `InContext.Lost` | link | a source no longer resolves; the value stays |
| `Mate.*` | | [mates.md](mates.md) |

Preconditions (violated = bug, `assert!`): a pose is rigid and proper; a path is not empty; a definition id is below the number of definitions; the definitions form a tree of nesting (checked when reading, `File.DefinitionCycle`).

## Costs

A realistic large assembly for this kernel: 300 components of 60 definitions, 900 mates, 3 levels of nesting, definitions of 50 to 2,000 faces (20,000 faces over all definitions, 120,000 over all occurrences).

| Item | Memory | Time |
|---|---|---|
| Component | about 160 bytes (name 8, pose 96, ids, flags) | — |
| Definition | its part's states (as an open part) and one tessellation | regenerated once: the sum over the 60 definitions, not the 300 components; in parallel on the pool |
| Mate | about 200 bytes plus its resolved elements | resolution O(log n) per reference, once per definition revision |
| Open | the definitions, not the occurrences | regeneration of the definitions + one residual evaluation and the degrees-of-freedom analysis of the solve (a QR per block, [mates.md](mates.md)) |
| View | meshes once per definition | sending a pose is 96 bytes per occurrence; a drag sends poses only |
| Exploded view | a step per moved set | O(steps × occurrences) to compose the shown poses |
| BOM | — | O(occurrences) |

Copying the geometry of every occurrence, as the earlier application did, would cost the 120,000 faces in memory and regeneration instead of the 20,000; instancing is what makes hundreds of components feasible. Inner loops (residuals of the solve, composing poses) allocate nothing.

The views of a drag must keep up with the pointer: the kernel's part of a frame is the solve of the moving mechanism and the encoding of its poses ([mates.md](mates.md), Costs), the viewer's part a matrix per occurrence. The viewer has no per-draw model matrix yet (it draws the part's meshes in world coordinates): it needs one transform per occurrence draw (or an instanced draw per definition body), which is rendering, not geometry.

## UI

- **Documents.** The store gets an `AssemblyDocument` beside `PartDocument`; the kind of a file is its `format`. The library (`PartLibrary`) offers parts and assemblies for Insert Component.
- **Command Toolbar.** A tab "Assembly": Insert Component, New Component, Edit Part (in context), Mate, Linear Component Pattern, Circular Component Pattern, Mirror Components, Move Component, Interference Detection, Exploded View, Bill of Materials, Plane, Axis (the earlier application's tab, `COMMAND_TABS.assembly`). Each command is a module registered in the registry; the frame knows none of them.
- **Tree.** Base planes and origin; the components in insertion order as `Label<k>` with a prefix for their state: `(f)` fixed, `(-)` degrees of freedom left, `(+)` conflicting; a component of a nested assembly expands into its components; the folder Mates with every mate (its kind's name and number, a marker for conflicting, lost or suppressed), and under each component the mates that reference it; patterns and mirrors with their instances; exploded views.
- **Component menu.** Edit Part, Fix / Float, Suppress, Hide, Copy Component (a new component of the same definition beside it), Replace Part, Delete (with its mates, or keeping them as lost), Open Part (the definition in its own window, a session of its own on the exported bytes; saving it back is Update from Library or Replace Part).
- **Insert Component.** A page with the library list and a file chooser; the component follows the pointer until a click places it at the point under the pointer (the kernel gives the point; open point 8 for smart mates on insert).
- **Exploded View.** A page with the steps of the view; selecting occurrences and dragging the gizmo adds a translate or rotate step; a button for the automatic spread with its factor; a toggle between exploded and assembled.
- **BOM.** A table with the structure choice and a CSV export.
- **Edit Part.** The other occurrences translucent; the part's own tree and Command Toolbar as in a part document; a banner with Exit; Update In-Context References in the component menu.
- **i18n keys** (the texts of the earlier application's `asm.*`, `explode.*` and `bom.*` keys are the source for English and German): `tab.assembly`; `command.insertComponent`, `command.newComponent`, `command.editInContext`, `command.mate`, `command.componentLinearPattern`, `command.componentCircularPattern`, `command.mirrorComponents`, `command.moveComponent`, `command.interference`, `command.explodedView`, `command.bom`; `tree.components`, `tree.mates`, `tree.explodedViews`, `tree.state.fixed`, `tree.state.free`, `tree.state.conflict`; `asm.component.instance` (the `Label<k>` pattern), `asm.menu.editPart`, `asm.menu.fix`, `asm.menu.float`, `asm.menu.suppress`, `asm.menu.hide`, `asm.menu.copy`, `asm.menu.replace`, `asm.menu.delete`, `asm.menu.deleteWithMates`, `asm.menu.open`, `asm.menu.updateInContext`, `asm.menu.updateFromLibrary`, `asm.outdated`, `asm.newComponent.label`; `explode.step`, `explode.translate`, `explode.rotate`, `explode.spread`, `explode.factor`, `explode.show`, `explode.collapse`; `bom.title`, `bom.structure.topLevel`, `bom.structure.partsOnly`, `bom.structure.indented`, `bom.column.item`, `bom.column.part`, `bom.column.quantity`, `bom.column.volume`, `bom.column.material`, `bom.column.massEach`, `bom.column.massTotal`, `bom.export`; and `error.<code>` for every code of the Contracts.

## Translation of old files

The translator (`kernel/crates/testing/src/fwpart.rs`) gains assemblies. What the old file holds and what it becomes:

| Old | New |
|---|---|
| `kind: "assembly"`, or no `kind` and the old `isAssemblyDoc` inference (at least one `insertPart`, every feature of the assembly kinds, no seeds) | an assembly; `hair-dryer-housing` is one by the inference |
| `insertPart { part, name, fixed, dx, dy, dz, axis, angle, place }` | a component of the definition of `part`; `fixed` as it is; the pose is the placement after the whole old regeneration, from the located block (not `dx…place`, which are only where the mates started) |
| `part` (embedded JSON) | a definition: a part translated by `translate_fwpart`, or, if it is itself an assembly, a nested assembly translated by this table; identical JSON contents become one definition; its `name` is the label |
| `insertPart` that failed in the old regeneration (`InsertPartMissing`, `InsertPartErrors`, `InsertPartEmpty`) | a suppressed component, so that what follows builds on what the old assembly had |
| `mate` | a mate ([mates.md](mates.md), Translation) |
| `cpattern`, `lpattern` with `bodies` (faces of components) | a component pattern of the components those faces belong to, with the axis or direction as the old pattern had it, where the instances' old final placements are the pattern's motions applied to the seed's final placement within `LINEAR_RESOLUTION`; otherwise (the seed was moved by a later mate after the old pattern copied it) each copy becomes a fixed component of the seed's definition at its old final placement, since the old copies did not follow the seed |
| `{kind: "std", id: "front" / "top" / "right"}` in a mate | the assembly's base plane Front, Top, Right, by the mapping the part translator already uses for standard planes |
| `stdRefs` (visibility of the standard planes) | the visibility of the base planes |
| `exploded { offsets, frozen: true }` | one exploded view with a `Translate` step per key with a non-zero offset |
| `exploded { frozen: false, factor }` | one exploded view with one `Spread { factor }` step of every occurrence |
| `material` of a part | the physical material of the definition, once there is one (open point 6); dropped until then |
| `seq`, `counters`, `rollback` of the assembly | not needed: the assembly has no feature order |
| `ctxFace` plane of a sketch in an inserted part (with its last `frame`) | translated by the part translator as a plane from its frame (the value), which it does not do yet: it needs this case; the link is recorded in the assembly where the face name resolves |

Old face names decode to occurrence paths without help: in `F2.C1@F1.1@F2.1` each mark `@<feature>.<k>` names, from the right, a feature of the enclosing document: `@F2.1` is the insert F2 of the top assembly, `@F1.1` the insert F1 inside F2's embedded assembly, and `F2.C1` a face name of the innermost part. A mark that names a pattern of the enclosing document is a pattern copy: in the assembly a component pattern's instance k, inside a part (`F4.S.h1@F5.4@F14.1`, copy 4 of the part's pattern F5) part of the face's name in that part, which the part translator resolves. An exploded key `S:<feature>` or `S:<feature>[k]` names the bodies the old feature made: the insert's whole component, or its k-th lump (for a nested rigid assembly, a body of one of its components).

What the translator needs from the old file's located block, written by the earlier code base when it regenerates the assembly:

1. Per `insertPart`: the transform from the embedded part's own coordinates to its place after the whole regeneration (the insert's placement followed by every mate's motion: the old `placed` entry), as origin and axes; whether it failed.
2. Per `mate`: per reference the face, edge or vertex it resolved to, as for part features (interior point and normal of the face, middle of the edge, the vertex), in the assembly's coordinates; the old sign of the mate (`Applied.sign`); its held values (`Held`: the hinge's zero, the gear's and rack's measures, the joint's pins); the error of the mate in the old regeneration.
3. Per pattern copy of components: its final placement.
4. Per exploded key: the name of one face of the lump and an interior point of it, so that the translator finds the occurrence (and the body of its definition) the offset moves.
5. Per embedded part: its own located block (the part translator needs it as for a part on its own), and per embedded assembly the same blocks recursively.

The translation is checked by solving the translated assembly: every mate holds at the translated poses (the solve moves nothing beyond `MATE_RESOLUTION`, [mates.md](mates.md)), and each component's degrees of freedom match the old tree's markers. A mate that does not hold makes the translation fail with the mate, not a silently different assembly.

Where the new behaviour differs from the old (documented for the user's release notes, not reproduced): the old solver moved the first reference's component of each mate, mate after mate, so that a later edit could move other components than the new minimal-motion solve moves; at the translated poses both agree. The old BOM counted lumps (above). The old automatic explode was centred on the box of all bodies; the new spread is centred on the box of the occurrences it moves, which is the same where it moves all.

## Tests

Unit tests per public function of `pm-assembly`, each normal case and each special case its description names:

- `Pose::new` (rigid and proper accepted; a reflection and a scale rejected), `then`, `inverse` (composition and inverse against `Transform`).
- `Assembly::insert_component` (a new definition; an identical content reuses the definition; instance numbers count per definition and are not reused after a delete).
- `OccurrencePath` and `OccurrenceReference::resolve`: a face of a top-level component; of a component two levels down (the pose is the composition, outermost last, checked against applying the poses one by one); a lost component name; a suppressed component on the path; a reference into a pattern instance and into a mirrored component.
- File round trip: write, read, write gives the same bytes; a pose that is not rigid is rejected; a cycle of definitions is rejected; identical definitions are stored once.
- Component pattern: the instance poses against the feature pattern's motions for the same layout (one function); a seed moved moves its instances; skipped instances are absent.
- Mirrored component: the pose is proper; every point of the mirrored occurrence is the reflection of the seed's point (the special case of a plane through the origin of the definition against the general case).
- Exploded view: step order, nesting (a step on a sub-assembly moves its components), a body step moves only that body, the spread against the old formula for a step of all occurrences.
- BOM: the three structures on a nested assembly with a part used at two levels; suppressed occurrences not counted; mirrored definitions as rows of their own.
- Edit in context: a sketch plane taken from another occurrence's face is a fixed plane in the part's coordinates; Update In-Context after moving that occurrence moves the plane; a lost source keeps the value.

Assembly tests (the counterpart of the part tests): the five old assemblies translated; for each, the counts (components, definitions, mates), every mate holding, the degrees of freedom per component, the total volume and centroid of all occurrences (`MassProperties::combined` of the transformed properties) against the old application's values, the exploded poses of the two old exploded views, and the BOM quantities. A synthetic assembly of 300 components (60 definitions) for the costs: open, one solve, one drag frame.

## Open points

1. **Flexible sub-assemblies.** The earlier application placed a nested assembly as one rigid body. Recommendation: rigid by default and as the translation; a later option per component makes a sub-assembly flexible: its free components become unknowns of the parent's solve with the sub-assembly's mates, the stored poses inside staying those of the sub-assembly's own file.
2. **Linked definitions.** Recommendation: every definition stored in the assembly file; a source with a hash; updating from the library only on request. True references to files outside the document are not possible in the app's storage today and would make opening depend on what lies elsewhere.
3. **Instance numbers.** Recommendation: stored and never reused; the alternative, counting at display, renames components when one is deleted.
4. **New component fixed or free.** Recommendation: fixed at the pose it is created at; the earlier application left it free.
5. **BOM counting.** Recommendation: occurrences, not lumps (above).
6. **Physical material.** The kernel has optical appearances only; mass in the BOM and the assembly's mass properties need a density per part (the earlier application had a material per part with a density table: steel, stainless, aluminium, brass, copper, titanium, ABS, PLA, nylon, POM, rubber, oak). A design of its own, outside this group; the BOM shows volumes until it exists.
7. **Insert Part into a part.** The earlier application also allowed `insertPart` (and mates between bodies) in a part, a derived part. No file of the corpus does this. Recommendation: a part feature Insert Part (the bodies of another part's final state, copied with their names under the feature) designed on its own; until then such a part is unsupported in translation.
8. **Smart mates on insert and drag** (a face dropped on a face proposes a mate): later.
9. **In-context ends of features** ("up to a face of another component"): needs a feature end at a fixed surface held as a value; recommendation: later, with the in-context sketch plane and converted curves first, which are what the earlier application had.
10. **Assembly reference geometry** beyond the base planes (planes and axes on components' faces, layout sketches): the earlier application had Plane and Axis in its assembly tab, which no file of the corpus uses. Recommendation: later; such a plane depends on poses and would be a derived object of the solve.
11. **Mirror of a symmetric part** as a rotated copy of the same definition instead of an opposite-hand definition: later, as an option of Mirror Components.
12. **Assembly features** (cuts across components, configurations): not in scope.

## Links to add

- README.md, list of features: an entry "Assemblies" linking here, to [mates.md](mates.md) and to [interference.md](interference.md); the structure section: the crate `pm-assembly`.
- [pattern.md](../pattern.md): component patterns use the same instance motions (section Patterns and mirrors of components here).
- [transform.md](../transform.md): a component's pose is a rigid motion; moving bodies in a part stays the feature Transform.
- [performance.md](../performance.md): the costs of opening an assembly and of a drag frame, once measured.
- The module documentation of the translator (`fwpart.rs`): the rows of the table in Translation of old files.
