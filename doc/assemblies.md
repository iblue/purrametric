# Assemblies: documents of placed parts

Status: signed off and built in the kernel, file, session, protocol and UI. The importer translates mates, linear and circular component patterns and exploded views within the limits under [Translation of old files](#translation-of-old-files).

This document specifies the assembly document: what an assembly holds (definitions, components, mates, patterns, mirrors, exploded views), how a component is placed and named, how a reference reaches a face of a part placed many times, where the new code lives in the layer order, what the session, the protocol and the UI add, how an assembly is stored, what it costs for hundreds of components, and how the assemblies of the earlier application are translated. How components are placed by mates is in [mates.md](mates.md); which bodies overlap is in [interference.md](interference.md). How the code is documented is in [writing-docs.md](writing-docs.md).

## Goal

1. **Compatibility.** Users of the earlier application open their assemblies with this kernel and get the same thing: the same components at the same places, every mate holding as it held, the same degrees of freedom, the same exploded view and the same bill of materials. The corpus of the earlier application has five assemblies (`tests/real-parts` of the earlier code base): `flange-coupling-assembly` (4 inserted parts, 8 mates, 1 circular pattern), `nema17-stepper-motor` (10, 22, 2, an exploded view of 20 offsets), `nema17-gearmotor` (23 inserted parts, one of them the stepper motor as a nested assembly; 51 mates with two gears and a lock; an exploded view of 45 offsets), `js-joystick` (100 inserted parts, 162 mates with gear and screw, 4 circular patterns, mates to the base planes) and `hair-dryer-housing` (2 inserted parts, no mates). The mate kinds used: concentric 101, coincident 67, lock 53, distance 26, parallel 7, width 5, gear 3, angle 2 (one with limits), screw 1.
2. **A kernel for large assemblies.** Assemblies of hundreds of components, a part used twenty times regenerated once, sub-assemblies nested to any depth, mates solved by one rule whatever their order, dragging a mechanism at interactive speed, and a file that opens without anything outside it.

What exists: a part (`pm_features::Part`, a linear list of features with cached states, O(1) to clone), its final state (`State`: the World, the bodies, the names), references by name (`FeaturesReference::resolve`), rigid copies of bodies across Worlds (`World::copy_body_from`, `World::transform_body`), the instance motions of a pattern (`PatternLayout`, private in `PatternFeature::instances`), the solvers of `pm-numerics` (`GaussNewton`, `Matrix::blocks`, QR with null space) and mass properties (`MassProperties`). The earlier application copied the geometry of every inserted part into one part body and moved its faces; that is not taken over (see the principle).

## Principle

**An assembly is a set of occurrences of definitions, each placed by a rigid motion. Nothing in an assembly changes a definition, and nothing in a definition depends on an assembly.**

1. **Definition.** A definition is a part or an assembly. Its geometry is the final state of the part (all its features, independent of the position of its rollback bar, which is an editing state) or, for an assembly, its occurrences. It is regenerated once, however often and wherever it is placed; its geometry is shared by all its occurrences and never copied into the assembly. A definition has an identity of its own in the document, the same at every level of nesting: a screw used by the top assembly and by two of its sub-assemblies is one definition, regenerated once, edited once and one row of the bill of materials. Identity is not content: two definitions may hold the same content, and an edit of one does not touch the other.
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
| Component inside a sub-assembly | any | stored in the sub-assembly, solved there by the sub-assembly's own mates; the sub-assembly's pose composed after it | known relative to the sub-assembly |
| Suppressed | any | none | absent; its mates are suppressed with it |
| Component of an empty definition (a new component before its first feature) | a part without bodies | stored | as placed or fixed; a reference to it fails `Lost` |

A sub-assembly is placed as one rigid body: its components keep the poses its own solve gave them, and the parent moves it as a whole. A flexible sub-assembly, whose free components the parent solves, is not part of this design (section Not part of this design).

### Cases: where a definition comes from

| Definition | Content in the assembly file | Updated |
|---|---|---|
| Embedded | a part: its part file, in full; an assembly: its components, mates, patterns, mirrors and exploded views | by editing it in context or opening it in its own window of the session |
| From the library | the same, plus its source (the library name and the hash of the content it was taken from) | only by the explicit command Update from Library, which replaces the content; the UI marks a definition whose library entry has another hash |
| Derived mirror | none: the reflection of another definition | follows its original |

An assembly file is complete in itself: every definition it uses is stored in it, and it opens identically whatever the library holds. Rejected: definitions as links to files outside the document. Opening would then depend on what lies elsewhere and on its version, the storage of the application has no place such a link could name, and a file sent to someone else would arrive without its parts. The source and its hash give what a link is wanted for, the notice that the library has moved on, without making the content depend on it.

**When a definition is made.** Inserting a component from bytes (a file, a library entry) reuses the definition of the document whose content is the same at that moment, and makes a new definition otherwise; inserting the same library part twice gives two components of one definition. This is a rule of the insert only. Afterwards the two are the same definition because they are, not because their contents compare equal: nothing merges definitions that become equal by editing, and Make Independent gives a component a definition of its own with the same content, which then goes its own way.

## Definition

### Data (`pm-assembly`)

```text
AssemblyDocument
  definitions: Vec<(DefinitionId, Definition)>   sorted by id; shared by every level of nesting
  next:        DefinitionId                      the next id; an id is never reused
  root:        DefinitionId                      the assembly the document shows; its content is an Assembly

Definition
  content:  Part(Part) | Assembly(Assembly) | Mirror { of: DefinitionId }
  label:    String                        the name the user gave the part, shown as typed (user data, not i18n)
  source:   Option<Source { library: String, hash: u64 }>
  revision: u64                           counts every change of the content

Assembly
  components:  Vec<Component>             in the order of insertion; the order is that of the tree, not of the solve
  mates:       Vec<Mate>                  a set; its order is only that of the tree (mates.md)
  patterns:    Vec<ComponentPattern>
  mirrors:     Vec<ComponentMirror>
  explodes:    Vec<ExplodedView>
  links:       Vec<InContextLink>         the in-context links of the definitions the document reaches; only the
                                          root's list is used (section Editing a part in context)
  counters:    NameCounters (Component, Mate, ComponentLinearPattern, ComponentCircularPattern, ComponentMirror,
                             ExplodedView, ExplodeStep)
  instances:   Vec<(DefinitionId, u32)>   per definition it uses, the next instance number

Component
  name:       Name                        Name::numbered(None, Token::Component, n); never reused
  definition: DefinitionId                a definition of the document
  instance:   u32                         the <k> of "Label<k>"; per definition and assembly, never reused
  pose:       Pose                        rigid and proper; the start of every solve
  fixed, suppressed, hidden: bool
  appearance: Option<Appearance>          a look that overrides the definition's

OccurrencePath  = Vec<Name>               component names from the root assembly down, at least one
OccurrenceReference { path: OccurrencePath, reference: Reference }
                                          an empty `reference` names the occurrence as a whole
```

The visibility of the base planes, base axes and origin is a setting of the view, as it is for a part, not data of the assembly.

Invariants of the document, established by `AssemblyDocument::new` and the reader and kept by every edit: the root is an assembly; every definition a component names exists; no assembly reaches itself through its components (the definitions form a directed graph without a cycle); every definition is reached from the root, so the edit that removes the last use of a definition removes the definition, and undo brings both back with the step before.

`Pose` is a `pm_numerics::Transform` with the invariant: rigid (`is_rigid`) and not a mirror (`!is_mirror`); established by `Pose::new`, which asserts both, and kept by `Pose::then` and `Pose::inverse`. Translation in mm, within `MODEL_EXTENT`.

`ComponentPattern { name, seeds: Vec<Name>, layout: PatternLayout, carriers: Vec<Option<OccurrencePath>>, skipped: Vec<(u32, u32)> }`: the layout is the feature pattern's; each of its directions or its axis (`AxisChoice`, in the order `PatternLayout` lists them) is chosen in the definition at the end of its carrier path and carried into the assembly by that occurrence's pose, or, without a carrier, in the assembly's own base planes and axes. A layout that reaches into the features of a part (a direction along a dimension, `up_to`, a varied sketch) is refused (`Assembly.PatternUnsupported`). Its instances are derived components named `CopyOf { owner: pattern, instance: (i, j) }.copied(seed)`, the constructor the copies of faces use, so that a reference to an instance survives a change of the count. `ComponentMirror { name, seeds, plane: OccurrenceReference or BasePlane }` likewise with one instance per seed, named `CopyOf { owner: mirror }.copied(seed)`. A pattern or a mirror belongs to the assembly its seeds are components of; the patterns and mirrors are edited in the root assembly, whose sub-assemblies are definitions shared by every use.

The seeds of a pattern or a mirror and the first component of each carrier path and plane path are stored components, never instances: a derived pose is a function of stored poses only, so there is no order in which derived poses are computed and no chain of instances of instances. Deleting the last seed of a pattern or a mirror deletes it.

`ExplodedView { name, steps: Vec<ExplodeStep> }`, `ExplodeStep { name, moved: Vec<(OccurrencePath, Option<Name of a body>)>, motion: Translate { direction, distance } | Rotate { origin, axis, angle } | Spread { factor } }` (section Exploded views); a rotation needs a point of its axis.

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

The tree shows a component as its definition's label and its instance, `Shaft<2>`, as the earlier application does. The instance number is stored, not counted: deleting `Shaft<1>` does not rename `Shaft<2>`, and the number of a deleted component is not given again. Counting at display would rename the components that remain whenever one is deleted.

A name is meaningful only within its definition: the same name in two definitions names two objects. On the wire an object of an assembly is the pair (occurrence path as `NameId`s of components, `NameId` of the object in its definition); the session's `NameTable` interns names as values, so the same value in two definitions has one id, and the path tells them apart.

### References

`OccurrenceReference::resolve(assembly, need)`:

1. Walk the path: each name must be a component of the assembly at its level (else `Reference.Lost` with the path up to the missing name); a suppressed component on the way makes the reference suppressed, not lost.
2. Resolve `reference` in the final state of the definition at the end with `FeaturesReference::resolve(state, need)`: `Lost`, `Ambiguous`, `WrongKind`, `Unclear` and `NotSingle` are those of the part (`ReferenceError`).
3. Compose the pose of the occurrence; the caller moves what it takes from the resolved entity (a point, a direction, an element of [mates.md](mates.md)) by it. Geometry is never copied for a reference.

A reference to an instance of a component pattern ends in that instance's name; one to a mirrored component resolves in the derived definition, whose names are those of the original under `MirroredDefinition`, as `Copy` names the faces of a mirrored body.

### File

An assembly file is JSON, `{"format": "purrametric-assembly", "version": 2, …}`, with `deny_unknown_fields` like the part file. A file of version 1 is brought to version 2 when it is read (`file/version_1.rs`), the part files in it as well:

```text
{ "format": "purrametric-assembly", "version": 2,
  "root":        id
  "next":        id
  "definitions": [{ "id", "label", "source"?,
                    "part": <part file>
                    | "assembly": { "names", "groups", "counters", "components", "mates"?, "patterns"?, "mirrors"?,
                                    "explodes"?, "links"?, "instances" }
                    | "mirror": {"of": id} }, …] }

component: { "name", "definition": id, "instance", "pose": {"origin", "x", "y"}, "fixed"?, "suppressed"?, "hidden"?,
             "appearance"? }
```

The definitions are one table for the whole document; a sub-assembly is an entry of it, not a file inside a file, and a part used at several levels is stored once. A part definition's content is a complete part file of its own, with its own name table: the same text the part has on its own, so that a part leaves an assembly as a file without conversion. An assembly definition carries the names of its own objects (components, mates, patterns, mirrors, exploded views) as a part file carries its names. Exporting an assembly definition writes a document with that definition as the root and the definitions it reaches.

The pose stores the origin and the x and y axes as exact `f64` (z = x × y); reading checks orthonormality within `ANGULAR_RESOLUTION` and rejects the file otherwise (`File.PoseNotRigid`), it does not orthonormalize: a file is read as it was written.

Two contents are the same, for the insert and for the hash of a source, if their canonical bytes (the definition as this kernel writes it) are equal.

## Algorithm

### Opening an assembly

1. Read the file and check the invariants of the document. Each part definition is regenerated as a part (`Part::restore`), all of them in parallel on the kernel's pool; a derived mirror after its original. The result per definition: its final `State` and, for the views, its tessellation.
2. Per assembly definition, a sub-assembly before the assemblies that use it: resolve every mate's references to elements in the coordinates of their definitions ([mates.md](mates.md)) and solve its mates from the stored poses, where the revisions of the assembly or of a definition it reaches changed since its last solve. A file written by this kernel stores solved poses, so the solve finds every mate holding and moves nothing ("for a start that is solved and equal to anchor, nothing moves", `GaussNewton::solve`); it only analyses the degrees of freedom.
3. Derive the poses of pattern instances and mirrored components.

### Changing an assembly

Every request makes a new document (a cheap clone: the table behind an `Arc`, each definition behind its own) and a step of the session's history, as a part does. A change to a part definition (editing it in context) regenerates that definition from the changed feature on, as a part does. Every assembly definition that has an occurrence of the changed definition then resolves again the mates that reference such an occurrence and solves, a sub-assembly before the assemblies that use it, because the poses a sub-assembly solves are what its parents place. A change to a mate, a component or a pose solves the assembly it belongs to from the stored poses, and then the assemblies that use it. The solved poses are stored in the new step: they are the start of the next solve.

### Patterns and mirrors of components

The instance motions M(i, j) of a component pattern are those of the feature pattern (`PatternLayout`), computed by one function: the private `PatternFeature::instances` becomes public as a method of `PatternLayout` that takes the resolved directions or axes and returns the motions, and the feature and the component pattern both call it (DRY; [pattern.md](pattern.md)). The pose of instance (i, j) of seed s is M(i, j) ∘ P(s). The direction or axis is resolved at the current poses of its occurrence, so an instance moves with the seed and with the component that carries the axis. In the solve, the pose of an instance is a function of those poses: a mate on an instance is an equation on the seed's (and the axis carrier's) unknowns by the chain rule ([mates.md](mates.md), "Cases: what a mate's references may be").

A mirrored component of seed s across the plane Π (a reflection S in the assembly) is an occurrence of the derived definition D′ = S₀(D), the mirror image of the seed's definition D across the Right plane of D (reflection S₀: x ↦ −x, the plane across which a part is conventionally left or right). Its pose is P′ = S ∘ P(s) ∘ S₀, a product of two reflections and a rigid motion, hence proper. For a part D, D′ is built by mirroring every body of D (the operation of the feature Mirror, which keeps the parametrization of every surface and is checked for handedness, [pattern.md](pattern.md) section 17). For an assembly D, D′ is the assembly of the mirror images of the definitions of its components, each at the pose S₀ ∘ P ∘ S₀ of its component's pose P, so that the rule goes through the nesting and every derived definition is the mirror image of one definition. A definition has one mirror image, however many components mirror it and across whatever planes: the mirror images of D across two planes differ by a rigid motion, which is in the pose. So the plane of D is a constant, not a choice; choosing it by how the seed lay when the mirror was made would let the same assembly hold different definitions depending on the order in which it was built.

### Exploded views

An exploded view changes only what is shown; it never changes poses or mates. Its steps apply in order: the shown pose of an occurrence is its solved pose followed by the motions of the steps that move it or an occurrence above it on its path, in step order. A step that names a body of an occurrence moves only that body (as the earlier application moved single lumps). The motion of `Spread { factor }` moves each named occurrence by factor × (centre of its box − centre of the box of all named occurrences), the boxes taken in the shown poses before the step; it is the earlier application's automatic explode, computed when shown, not frozen. Dragging an occurrence in the explode mode adds or edits a `Translate` step; the gizmo's rotation snaps to 45° in the UI only (a screen convenience), and the kernel stores the angle it receives.

### Bill of materials

The quantity of a definition is the number of its occurrences that are not suppressed, counted through the nesting according to the chosen structure:

| Structure | Rows | Quantity |
|---|---|---|
| Top level | each definition used directly by the top assembly (sub-assemblies as one row) | occurrences at the top level |
| Parts only | each part definition anywhere | occurrences of the part through all levels (a part in a sub-assembly used 3 times, inside it twice: 6) |
| Indented | the tree of definitions | per level, occurrences in the parent |

A row is a definition, by its identity: a part used at several levels of nesting is one row, and two definitions of the same content are two rows. Derived mirror definitions are rows of their own ("opposite hand"). Columns: item number, label, quantity, volume (the part's solids, `MassProperties`), and mass and material once a part has a physical material (the kernel has none yet; section Open points). The earlier application counted bodies of the innermost part and so listed a part of two lumps with twice its quantity; counting occurrences is what every BOM means, and the difference appears only for parts of several bodies. The CSV export (semicolons, as before) is written by the UI from the rows the kernel sends; the header texts come from the i18n.

### Editing a part in context

`EditInContext { path }` makes the definition at the end of the path the active part of the session: every request of a part session (features, sketches, rollback, undo inside the edit) applies to it. The views show the assembly with the edited occurrence's frame as the frame of the part: every other occurrence is shown under P(edited)⁻¹ ∘ P(other), translucent; the part's own geometry is in its own coordinates, as it would be in its own window.

The other occurrences are shown where the mates place them, also while the assembly shows an exploded view: what the part takes from them lies there, not where the exploded view moves them.

A selection of geometry of another occurrence in a part request becomes a value, by the one rule of the principle:

| Selection in context | Becomes in the part | Recorded link |
|---|---|---|
| A planar face as the plane of a sketch or construction plane | a fixed plane: the frame of the face's plane in the part's coordinates | (part feature, occurrence reference) |
| Vertices, edges, their middles and centres and faces, by any operation of a sketch that takes an object outside it | a held derivation of the sketch with the points and curves it made, fixed in the sketch's coordinates | per object taken (derivation, occurrence reference) |

A plane as a value is a construction plane given by a point and its normal, `PlaneDefinition::Fixed { point, normal }`; its frame follows from the normal by the rule of every construction plane, the frame of the offset plane it coincides with, so the value has no x axis of its own to store. A sketch in context lies on such a plane, made before it, or on a plane of the part itself.

**An object of another component is an object outside the sketch like one of the part** ([sketch-outside.md](sketch-outside.md)), so that every way to take one (a click of a drawing tool, a relation, a dimension, Convert Entities, Pierce, Silhouette, an Offset) takes both by the same code and the same rules. Two things differ, and one place knows each:

- **Its name.** The sketch knows the object x of the occurrence c1 / c2 as `c1 · Copy(c2 · Copy(x))` (`Name::of_component`), the name a copy of x by these components would have. So two occurrences of one part offer different objects, no object of the part has the name of one, and the relations of names that let an object go on under another name (cut, joined, renamed) hold for it as they do for x.
- **Where it lies.** The part is asked in its own coordinates, with the frame of the sketch carried there by P(edited)⁻¹ ∘ P(other) (`Surroundings`, `Neighbour` of `pm-assembly`). So a circle, an ellipse and a spline become there what they become for a sketch of their own part.

While the sketch is open its derivations are **live** on these names. When it closes, the part gets them **held** (`Derivation::held`: without sources, with what they yielded), and the root assembly gets the sources as links. So the part stands alone and a file of it opens without the assembly; the format of both files is the one from before. Opening the sketch again in context makes them live again without moving anything: only the update moves what was taken.

| Case | Rule |
|---|---|
| objects of several components in one derivation | refused (`InContext.Mixed`): a derivation follows one part. The UI sends one derivation per component |
| an object of the occurrence edited itself, or inside it | refused (`InContext.Itself`): the part has it as its own object |
| an object that gives no such image (a text, a curved edge to offset it by nothing, a face without a silhouette) | refused with the reason of a sketch of the part, wrapped with the component (`InContext.Taken`) |
| an object of another component in a Surface Sketch | refused: it lies on none of the Faces the sketch is drawn on |
| a sketch in space | takes the object as it lies, as from the part, and is offered the middles and the centres of its edges |
| the same object taken twice | one point, one entity, as from the part |
| the part is edited from another occurrence than the one a link was made from | the derivation stays held, and the sketch shows what it follows and from where; its link is broken only from there (`InContext.Elsewhere`), as what it holds lies where the component lies as seen from there |
| the sketch is copied (Transform Sketch, a copied feature) | the copy holds the geometry without a link |
| the edit is undone, or the sketch closed without OK | the links are those of the step shown |

The links live in the root assembly of the document, per definition: `InContextLink { definition, feature: Name of the part feature or of the derivation of a sketch, source: OccurrenceReference, edited_from: OccurrencePath }`. The root is where the paths of `source` and `edited_from` start. A link that holds nothing any more is dropped with the next step: of a definition that is no longer reached, of a feature or a derivation the part no longer has (a broken link is one), and of an occurrence that places another definition now.

`UpdateInContext { definition }` evaluates each source at the current poses, transforms it into the frame of the occurrence it was edited from, and writes the new values into the part as one edit (a new revision of the definition that every occurrence shares). The features are updated first to last, so that a sketch on a plane taken in context takes its geometry where the plane lies now. A sketch takes all its derivations at once and is solved with them, as after a change of a feature before it: what the user hung on an edge goes along with it. What a source is called now is written into its link.

| After the last update | The update |
|---|---|
| the other component moved or turned, or the edited one did | the geometry goes where the object lies as seen from the part |
| the part of the other component changed | the object goes on by the rules of an object of the part: renamed, cut, joined, shortened |
| the object, the component or the assembly around it is gone; the component is suppressed; another part stands in its place, without the object | reported (`InContext.Lost`) with what holds the value and why, as long as it is so; the value stays. If it is there again, the next update takes it |
| one of several objects of a derivation is gone | the whole derivation stays, as it follows one state of the part; the other derivations of the sketch follow |
| the sketch has no solution with what it would take | reported for the sketch with the reason of the solver; the whole sketch stays |
| a feature before the sketch is not computed (it failed, or the part is rolled back before it) | reported (`InContext.NotComputed`); the sketch stays |

A definition used by several components shares the edit, as in the earlier application, where every instance with identical content took it.

### New component

`NewComponent { pose }` adds an embedded empty part as a new definition (label from the UI, e.g. the i18n's default name and a number) and a component of it at the pose given (identity by default), then enters `EditInContext` on it. The new component is fixed: what the user draws in context is drawn against the other occurrences where they stand, and it would lose that place with the first solve that moved it. The user floats it like any fixed component. The earlier application left it free; none of its files depends on that.

### Where the code lives

A new crate `pm-assembly` (`kernel/crates/assembly`) holds the document, its definitions and assemblies, its references, the mate solve ([mates.md](mates.md)), patterns, mirrors, exploded views and the BOM. It sits above `features` and below `api`:

```toml
testing  = [ …, "assembly", … ]
api      = [ "protocol", "assembly", "features", … ]
assembly = [
  "features", "operations", "analysis", "face-algorithms", "oriented-geometry", "topology", "sketch", "subd", "font",
  "expression", "geometric-algorithms", "geometry", "numerics", "naming", "errors", "trace", "cache", "arena",
]
```

The file is written and read in `pm-api`, in a module beside the part file (`file.rs`), as the part file is: `pm-features` holds the part without any serialization, and `pm-api` maps it to the file and to the protocol. The assembly file module maps the document the same way and calls the part file module for the content of each part definition, so there is one implementation of the part file and no serialization in `pm-assembly`.

`protocol` stays without dependencies: it gains plain types for assemblies (below). The interference function is in `pm-operations` because parts use it too ([interference.md](interference.md)). New in lower crates, each where its type lives: the exponential map of a rotation vector and its Jacobian (`pm-numerics`, [mates.md](mates.md)); the public instance motions of `PatternLayout` and the construction plane `PlaneDefinition::Fixed` (`pm-features`); `MassProperties::transformed` under a rigid motion (`pm-analysis`; the BOM and the mass properties of an assembly need the properties of a body in the assembly's frame without moving it).

### Session

`SessionState` holds a document: a part (as now) or an assembly (`AssemblyHistory`: steps of `AssemblyDocument`, each a cheap clone, with the failure of the step). One session per open document; editing in context is a mode of the assembly's session, and its part edits are steps of the assembly's history, so undo crosses the edit as the user expects.

The requests of a part act on the part document, or on the part edited in context; outside an edit an assembly refuses them (`WrongState` `PartOpen`). Within an edit, undo goes back only over the steps made in it and redo forward only to a step made editing the same definition, so that the edit is never left by undo; once it ended, undo walks every step, those of the edit included. While a part is edited in context the requests that change the assembly are refused (`InContextClosed`) but those of the edit (`AddInContextPlane`, `UpdateInContext` of the edited definition). A step made in the edit keeps the part with the failure of its regeneration up to the rollback marker, which the part view shows.

Views: a part document sends `ModelView`s as now. An assembly sends an `AssemblyView`:

```text
ReplyBody::Assembly { assembly: AssemblyView, meshes: [DefinitionMeshes { definition, view: ModelView }] }
AssemblyView
  root, definitions: [{ id, label, kind: Part | Assembly | Mirror { of }, source?, failure? }]
  occurrences: [{ path: [NameId], definition, pose: { origin, x, y, z }, origin: Component { instance }
                  | PatternInstance { pattern, seed, index } | Mirrored { mirror, seed }, fixed, suppressed, hidden,
                  look?, bodies: [{ body, pose }] }]                    depth first, the tree's order
  patterns, mirrors, explodes                                            of the root, with their specs for the pages
  exploded?, problems: [ErrorView], editing?: { path, definition }, can_undo, can_redo
```

The meshes of a definition are a model view of its bodies in its own coordinates, sent when its build or the quality changed (the session keeps per definition the build it sent, compared by identity, so that a step back in the history sends what it shows) and drawn once per occurrence under its pose; a drag frame answers `Placed`, the occurrences and the mates only. In an exploded view shown an occurrence's pose is its shown pose, and the bodies a step moves on their own have their own poses. The base planes are those of the handshake, as for a part. A reply inside an edit in context is that of a part, and every one that begins the edit or changes the part (a feature edit, undo and redo, a closed sketch or cage, an in-context value) carries the assembly around it: `around: InContextAround { assembly, meshes }` on `Part`, `SketchClosed` and `SubdClosed`. Its occurrences have their poses in the frame of the occurrence edited, P(edited)⁻¹ ∘ P(other), composed by the kernel, and its meshes are those of every definition whose build changed, the edited part among them: by the one rule of the meshes, every other occurrence of the part and every mirror image of it shows the part as the edit leaves it, and the occurrence edited is the part's own view. When the edit ends the assembly comes as `ReplyBody::Assembly`, its poses in the root again. An occurrence also carries the solve's state of its component (fixed, fully defined, degrees of freedom left, conflicting; [mates.md](mates.md)).

### Protocol requests

The requests of an assembly are `RequestBody::Assembly { request: AssemblyRequest }`; `Undo`, `Redo` and `Refresh` act on whatever document the session holds. Components are named by their names in the root, whose components are the ones an edit acts on; an occurrence below is named by its path. The UI sends no pose it computed: a component is inserted at a point the kernel gave, and moved by the motion of the gizmo's handle after its pose (`ComponentMotion`: a shift, or a turn about an axis through a point).

| Request | Effect |
|---|---|
| `NewAssembly { label }`, `OpenAssembly { bytes }`, `SaveAssembly` | as for parts |
| `InsertComponent { definition: Bytes(part or assembly file, label, source) or Existing(DefinitionId), at }` | adds a component to the root assembly; bytes whose content a definition of the document has reuse that definition (section Cases: where a definition comes from); an assembly file brings its definitions, each reused or added by the same rule; a definition that reaches the root is refused (`Definition.Cycle`) |
| `MakeIndependent { component }` | gives the component a new definition with the content of its old one; its mates and the references to it are kept, because the names in the content are the same |
| `NewComponent { label, at }` | section New component |
| `SetComponent { component, fixed?, suppressed?, hidden?, look? }` | |
| `DeleteComponents { components, with_mates }` | mates that reference a deleted component are deleted with it, or kept and reported with their lost reference |
| `ReplaceDefinition { component, definition }` | references are resolved again by name in the new definition; the lost ones are reported |
| `MoveComponent { component, motion }` | the pose followed by the motion; with the mates, solves with the component anchored there ([mates.md](mates.md), Drag) |
| `Drag { path, grab, origin, direction }`, `EndDrag` | [mates.md](mates.md) |
| `AddMate`, `EditMate`, `DeleteMates`, `SuppressMate`, `PreviewMate`, `MateKinds` | [mates.md](mates.md) |
| `AddComponentPattern`, `AddComponentMirror` and their edits | |
| `DeleteAssemblyObject { name }` | a component pattern, a component mirror, an exploded view or a step |
| `AddExplodedView`, `EditExplodeStep { view, step?, moved, motion }`, `ShowExploded { view or none }` | |
| `Bom { structure }` | rows (definition, label, quantity, volume, mass) |
| `Interference { scope, options }`, `InterferenceRegion { a, b }` | [interference.md](interference.md) |
| `EditInContext { path }`, `ExitInContext`, `UpdateInContext { definition }` | section Editing a part in context |
| `AddInContextPlane { source: OccurrenceReference }` | in an edit: a fixed plane where the face or plane of another occurrence lies, linked to it; a sketch is then placed on it as on any plane, so that no request of a part has to name an object of another definition |
| `SketchSurroundings { path }` (a request of a part) | with a sketch open in an edit: the names the sketch knows the faces, edges and vertices of the component by, per name in its definition |
| `SnapPoints { anchor, around }` (a request of a part) | the points of the edges of the components `around` as well |
| `SketchOp::HoldDerivation { derivation }` | breaks the link of a derivation, to a component or to the part: it keeps what it made |
| `UpdateFromLibrary { definition, bytes, hash }` | replaces the content; references resolved again |
| `ExportDefinition { definition }` | the part file of a part definition, or the assembly file with an assembly definition as its root and the definitions it reaches, e.g. to put it into the library |

## Contracts

`AssemblyError`, codes with data, no text:

| Code | Data | When |
|---|---|---|
| `File.Format`, `File.Version` | —, the version | not an assembly file, or a newer version |
| `File.PoseNotRigid` | component | a stored pose not rigid and proper within `ANGULAR_RESOLUTION` |
| `File.DefinitionCycle`, `File.DefinitionMissing`, `File.DefinitionUnused` | definition | a file with an assembly that reaches itself, with a component of a definition it does not hold, or with a definition its root does not reach |
| `Definition.Cycle` | definition | inserting or replacing a definition that reaches the assembly it would be placed in |
| `Definition.Missing`, `Definition.Unused` | definition | a request names a definition the document does not hold; a definition the root does not reach |
| `Definition.NotAPart` | definition | a definition edited or updated in context that is no part |
| `Definition.MirrorPlaced` | definition | a component that would place a mirror image itself: only a component mirror places one |
| `Definition.ContentKind` | definition | the content of a definition replaced by content of the other kind (a part by an assembly or the reverse) |
| `Definition.Measure.Area`, `Definition.Measure.MassProperties` | definition | a body of a part definition whose surface area or mass properties do not converge, for the bill of materials |
| `Assembly.Malformed.*` | — | the data of a document break one of its invariants, a reader's check: `DefinitionIds`, `RootNotAssembly`, `MirrorOfMirror`, `TwoMirrors`, `Names`, `Counters`, `Seeds`, `Carriers`, `MirrorPlaced` |
| `Assembly.UnknownName` | name | the root has no component, pattern, mirror, exploded view or step of the name a request gives |
| `Assembly.PatternUnsupported` | pattern | a component pattern whose layout reaches into the features of a part: a direction up to a reference, a dimension of a sketch, a varied sketch |
| `Assembly.NotASeed` | pattern or mirror | a seed, or the first component of the path its direction, axis or plane lies on, is no stored component of the root, or it has no seed |
| `Reference.Lost`, `.Ambiguous`, `.WrongKind`, … | the objects of the part's error, then the path | from `OccurrenceReference::resolve` (above); a component of the path that is gone is `Reference.Lost` |
| `Reference.Suppressed` | path | a reference through a suppressed component |
| `Component.NotAPart` | path | an occurrence that must be of a part (the part edited in context, the object of a reference) is of an assembly |
| `Component.PoseOutside` | — | a pose whose origin lies outside the model space |
| `Pattern.*` | pattern, then the error of `PatternLayout` | a component pattern's direction or axis does not resolve or does not fit |
| `Mirror.PlaneLost.*` | mirror, then the error of the plane | its plane does not resolve or is no plane |
| `InContext.Lost.*` | the part feature or the derivation, then the error of the source | a source no longer resolves, or the sketch cannot take it; the value stays |
| `InContext.Itself` | — | an in-context value to be taken from the occurrence edited itself |
| `InContext.Mixed` | — | a derivation of objects of several components, or of a component and the part |
| `InContext.Taken.*` | the component, then the error of the sketch or of the feature | an object of a component that gives no such geometry |
| `InContext.Elsewhere` | the component it was edited from then | a link to be broken that was made while the part was edited from another occurrence |
| `InContext.NotComputed` | the feature | a sketch to be updated whose input is not computed |
| `Explode.Motion` | — | the motion of a step with a number out of its range: a direction or an axis of no length, a factor not above 0 |
| `Explode.Missing` | step, the path, the body | a step moves an occurrence that is gone or suppressed, or a body its definition does not have |
| `Mate.*` | | [mates.md](mates.md) |

A part definition whose regeneration failed is no error of the assembly: the definition's `failure` in the view names its first failing feature and the error (`Definition.MirrorImage.Surface`, `.Curve` or `.Tolerance` for a mirror image that could not be built); the component shows what the part builds, and the tree marks it.

Preconditions (violated = bug, `assert!`): a pose is rigid and proper; a path is not empty; a definition id is one of the document; the invariants of the document hold (checked when reading, `File.DefinitionCycle`, `File.DefinitionMissing`, `File.DefinitionUnused`).

## Costs

A realistic large assembly for this kernel: 300 components of 60 definitions, 900 mates, 3 levels of nesting, definitions of 50 to 2,000 faces (20,000 faces over all definitions, 120,000 over all occurrences).

| Item | Memory | Time |
|---|---|---|
| Component | about 160 bytes (name 8, pose 96, ids, flags) | — |
| Definition | its part's states (as an open part) and one tessellation | regenerated once in the document, at whatever levels it is used: the sum over the 60 definitions, not the 300 components; in parallel on the pool |
| Insert from bytes | the canonical bytes of the new content while it is compared | reading and writing the content once, a hash of it, and a comparison with the definitions of the same hash |
| Mate | about 200 bytes plus its resolved elements | resolution O(log n) per reference, once per definition revision |
| Open | the definitions, not the occurrences | regeneration of the definitions + one residual evaluation and the degrees-of-freedom analysis of the solve (a QR per block, [mates.md](mates.md)) |
| View | meshes once per definition | sending a pose is 96 bytes per occurrence; a drag sends poses only |
| Exploded view | a step per moved set | O(steps × occurrences) to compose the shown poses |
| BOM | — | O(occurrences) |

Copying the geometry of every occurrence, as the earlier application did, would cost the 120,000 faces in memory and regeneration instead of the 20,000; instancing is what makes hundreds of components feasible. Inner loops (residuals of the solve, composing poses) allocate nothing.

The views of a drag must keep up with the pointer: the kernel's part of a frame is the solve of the moving mechanism and the encoding of its poses ([mates.md](mates.md), Costs), the viewer's part a matrix per occurrence. The viewer has no per-draw model matrix yet (it draws the part's meshes in world coordinates): it needs one transform per occurrence draw (or an instanced draw per definition body), which is rendering, not geometry.

## UI

- **Documents.** The store holds an `AssemblyDocument` beside the part; the kind of a file is its `format`, the kind of the open document whether the store holds an assembly, also while a part of it is edited in context. The title bar, the name offered when an unnamed document is first stored and the root of the tree name the document by its kind. The library (`PartLibrary`) holds parts and assemblies alike and offers both for Insert Component.
- **Command Toolbar.** While the assembly is the model the tab "Assembly" stands in place of the tabs of a part (the tab Debug stays): Insert Component, New Component, Edit Part (in context), Linear Component Pattern, Circular Component Pattern, Mirror Components, Move Component, Exploded View, Bill of Materials. Mate ([mates.md](mates.md)) and Interference Detection ([interference.md](interference.md)) are on it too. Each command is a module registered in the registry; the frame knows none of them. The file commands, undo and redo act on the assembly; while a part is edited in context, undo and redo act on the steps of the edit and Save stores the assembly.
- **Tree.** The root, the base planes; the components in insertion order as `Label<k>` with a prefix for their state: `(f)` fixed, `(-)` placed freely; suppressed and hidden ones dimmed, a definition whose regeneration failed with its error, a library part of another version than the library holds marked outdated; a component of a nested assembly expands into its components; patterns and mirrors with their instances; the folder Exploded Views with each view and its steps. The folder Mates, the mates under each component and the prefix `(+)` for conflicting come with the mates.
- **Component menu.** Edit Part, Update In-Context References, Fix / Float, Suppress / Unsuppress, Hide / Show, Copy Component (a new component of the same definition beside it), Make Independent, Replace Part, Open Part, Update from Library, Delete. The flags are set per selected component, one request each, so that several components set at once are several steps of the history. Open Part opens the exported part of the definition in place of the assembly, after a question: a page holds one document, and no page hands bytes to another one yet, which a window of its own would need. Delete with or without the mates comes with the mates.
- **Insert Component.** A page with the parts of the library, a file chooser and the definitions of the assembly; once one is chosen the component follows the pointer, drawn with its meshes where the document holds its definition (one chosen from the assembly, or the same version of a library entry the assembly holds), else as a mark; a click places it at the point the kernel gives under the pointer, OK at the origin.
- **Move Component.** The handles of a rigid motion at the component's origin along the axes of the world: arrows and squares shift, arcs turn; the motion is sent when the drag ends. A shift can also be typed on the page.
- **Component patterns and Mirror Components.** The pattern pages have the rows of the patterns of features where components can use them: per direction an axis of the world or a face of a component, reversed or not, the spacing, the number of instances and the increment; a second direction, for a linear pattern with Pattern seed only, for a circular one symmetric or an arm of its own; and for a pattern that exists the instances to skip, which a click on an instance (in the view or the tree) skips or brings back, as its faces cannot carry the pattern's own direction. A new pattern has no instances to click until it is made. Mirror Components: the seeds and the plane, a base plane or a planar face of a component.
- **Exploded View.** A page with the steps of the view, each removable; the components the next step moves are picked, and a drag of the handles at the first of them adds a translate or rotate step; the spread moves the components picked away from the centre of all of them by its factor; a button between exploded and assembled; a double click on a view in the tree does the same.
- **BOM.** A dialog with the three structures, item numbers by level, quantity and volume; the CSV export is written by the UI from the rows the kernel sends (`;` between fields, a field with a separator, a quote or a line break quoted).
- **Edit Part.** The other occurrences translucent, drawn in the frame of the part edited; the part's own tree and Command Toolbar as in a part document; a banner with Update In-Context References and Exit Part. The context menu on a face of another component offers In-Context Plane. In an open sketch the pointer finds the vertices, edges and faces of the other components as those of the part; the first time it meets a component the store asks the kernel for the names the sketch knows its objects by (`SketchSurroundings`), and what the user does before the answer waits for it. Of two corners or edges under the pointer the nearer on the screen is taken, whoever has it, and where the part touches the component that of the part. The page of the sketch lists the derivations that follow a component, with the component and, for a link made from another occurrence, with that; it breaks their links and says below which of them no longer follow, and why.
- **Problems.** What the assembly cannot place, show or bring up to date (`AssemblyView.problems`) stands above the tree as long as it is so: above that of the assembly, and above that of the part while one is edited in context.
- **i18n keys**, in English and German: `tab.assembly`; `command.newAssembly`, `command.insertComponent`, `command.newComponent`, `command.editInContext`, `command.exitInContext`, `command.inContextPlane`, `command.componentLinearPattern`, `command.componentCircularPattern`, `command.mirrorComponents`, `command.moveComponent`, `command.explodedView`, `command.bom`; `tree.explodedViews`, `tree.state.fixed`, `tree.state.free`; `asm.component.instance` (the `Label<k>` pattern), `asm.menu.*` for the component menu, `asm.outdated`, `asm.newComponent.label`, the texts of the pages under `asm.*`; `explode.stepText`, `explode.translate`, `explode.rotate`, `explode.spread`, `explode.factor`, `explode.show`, `explode.collapse`; `bom.title`, `bom.structure.*`, `bom.column.item`, `bom.column.part`, `bom.column.quantity`, `bom.column.volume`, `bom.export`; `document.unnamedAssembly`, `document.defaultAssemblyName`, `title.renameAssembly`, `title.renameAssemblyTip`; and `error.<code>` for every code of the Contracts, with the wrappers `Pattern`, `Mirror.PlaneLost` and `InContext.Lost`, and `wrongState.AssemblyOpen`, `.InContextOpen`, `.InContextClosed`, `.PartOpen`. The keys of the mates (`command.mate`, `tree.mates`, `tree.state.conflict`, `asm.menu.deleteWithMates`) and of Interference Detection come with them, the columns of material and mass with the physical material.

## Translation of old files

The translator (`kernel/crates/fwpart/src/lib.rs`) gains assemblies. What the old file holds and what it becomes:

| Old | New |
|---|---|
| `kind: "assembly"`, or no `kind` and the old `isAssemblyDoc` inference (at least one `insertPart`, every feature of the assembly kinds, no seeds) | an assembly; `hair-dryer-housing` is one by the inference |
| `insertPart { part, name, fixed, dx, dy, dz, axis, angle, place, source }` | a component of the definition of `part`; `fixed` as it is; the pose is the placement after the whole old regeneration, from the located block (not `dx…place`, which are only where the mates started); `source`, the file the embedded part was taken from, changes nothing the file holds |
| `part` (embedded JSON) | a definition: a part translated by `translate_fwpart`, or, if it is itself an assembly, an assembly definition translated by this table; identical JSON contents become one definition, at whatever level of nesting they are embedded (the old application treated identical content as one part); its `name` is the label |
| `insertPart` suppressed | a suppressed component at the placement of its run aside |
| `insertPart` that failed in the old regeneration (`InsertPartMissing`, `InsertPartErrors`, `InsertPartEmpty`) | a suppressed component, so that what follows builds on what the old assembly had: of its part as far as it translates, of an empty part where the file holds none, at the identity pose, since the old regeneration placed nothing |
| `mate` | a mate ([mates.md](mates.md), Translation of old files) |
| `cpattern`, `lpattern` with `bodies` (faces of components) | a component pattern of the components those faces belong to, with the axis or direction as the old pattern had it, where the instances' old final placements are the pattern's motions applied to the seed's final placement within `LINEAR_RESOLUTION`; otherwise (the seed was moved by a later mate after the old pattern copied it) each copy becomes a fixed component of the seed's definition at its old final placement, since the old copies did not follow the seed |
| `{kind: "std", id: "front" / "top" / "right"}` in a mate | the assembly's base plane Front, Top, Right, by the mapping the part translator already uses for standard planes |
| `stdRefs` (visibility of the standard planes) | the visibility of the base planes |
| `exploded { offsets, frozen: true }` | one exploded view with a `Translate` step per key with a non-zero offset |
| `exploded { frozen: false, factor }` | one exploded view with one `Spread { factor }` step of every occurrence |
| `material` of a part | the physical material of the definition, once there is one (section Open points); dropped until then |
| `seq`, `counters` of the assembly | not needed: the assembly has no feature order |
| `rollback` of the assembly | none: an assembly of this kernel has no rollback, and one rolled back is unsupported |
| `ctxFace` plane of a sketch in an inserted part (with its last `frame`) | translated by the part translator as a plane from its frame (the value), which it does not do yet: it needs this case; the link is recorded in the assembly where the face name resolves |

Old face names decode to occurrence paths without help: in `F2.C1@F1.1@F2.1` each mark `@<feature>.<k>` names, from the right, a feature of the enclosing document: `@F2.1` is the insert F2 of the top assembly, `@F1.1` the insert F1 inside F2's embedded assembly, and `F2.C1` a face name of the innermost part. A mark that names a pattern of the enclosing document is a pattern copy: in the assembly a component pattern's instance k, inside a part (`F4.S.h1@F5.4@F14.1`, copy 4 of the part's pattern F5) part of the face's name in that part, which the part translator resolves. An exploded key `S:<feature>` or `S:<feature>[k]` names the bodies the old feature made: the insert's whole component, or its k-th lump (for a nested rigid assembly, a body of one of its components).

What the translator needs from the old file's located block, written by the earlier code base when it regenerates the assembly:

1. Per `insertPart`: the transform from the embedded part's own coordinates to its place after the whole regeneration (the insert's placement followed by every mate's motion: the old `placed` entry), as origin and axes; whether it failed.
2. Per `mate`: per reference the face, edge or vertex it resolved to, as for part features (the interior point and normal of each piece of a face, the middle of an edge, a vertex: `faces`, `edge`, `vertex`), in the assembly's coordinates in the state before the mate; the placement in that state of every component (and pattern copy) its references lie in, keyed by the marks of its faces' names from the outermost insert on as the old units are (`placed`: `{"F2.1": {origin, x, y, z}, "F6.1@F12.2": …}`), so that the translator carries each point into the coordinates of its definition; the old sign of the mate (`applied.sign`); its held values (`applied.held`: the hinge's zero, the gear's and rack's measures, the joint's pins); the error of the mate in the old regeneration.
3. Each component pattern's `located.copies` gives the final placement of every copy by its full key, e.g. `F6.1@F12.2`. A skipped position retains its number and has no entry.
4. The assembly's `located.lumps` maps each exploded key to a Face name and an interior point in final assembly coordinates. The marks identify the occurrence. Where the part has several solid Bodies the point identifies the Body in that definition.
5. Per embedded part: its own located block (the part translator needs it as for a part on its own), and per embedded assembly the same blocks recursively.

The [shipped locator](../app/public/earlier/SOURCE.md) records these data when opening an old file. The insert's `located.placed` and the pattern's `located.copies` are final poses. The mate's `located.placed` records poses immediately before that mate, when its references were located. Each placement gives the origin and local axes. To resolve a Face inside a rigid subassembly, the translator keeps the transform within the subassembly and places its outermost member at the recorded pose before the mate. The inverse carries the point into the part. The solver checks the resulting reference at the final poses.

Part and assembly patterns share one layout reader and the kernel's instance motions. The document resolves the axes. Parts can use sketch lines and world axes. Assembly translation currently takes world axes and whole, single-solid root inserts with constant counts. It maps the one-based index `(i, j)` to the old copy number `(j − 1) × first_count + i − 1`. The seed occupies number zero. Every unskipped index must have one final placement per seed. A missing, extra or malformed placement stops the translation before the pattern.

The translator compares both poses on every corner of the seed definition's bounding box. The maximum displacement bounds that of every point in the box. If the bound is within `LINEAR_RESOLUTION` for every copy, the pattern remains editable. Otherwise every copy becomes a fixed component of its seed's definition. Skipping one index would remove all its seeds. Both representations use the same old keys for later mates and exploded views. For n copies the lookup takes O(n log n) time and O(n) space in addition to the kernel's generation of the pattern. The trial document is installed only after every copy resolves.

A frozen exploded view moves the whole component for `S:<insert>`. This also preserves a step for a suppressed insert without a Face. The view reports the component as missing while it is suppressed. Individual lumps and pattern copies use `located.lumps` to identify their targets. A spread includes pattern members. The [importer](../kernel/crates/fwpart/src/assembly.rs) leaves `stdRefs` and `material` out with a note. Context planes (`ctxFace`) remain open.

**Where the translation of an assembly ends.** As that of a part ([fwpart-compatibility.md](fwpart-compatibility.md#where-a-translation-ends)): the translated assembly is the longest beginning of its features (inserts, mates, patterns of components) that this kernel translates, the translation stops at the first that is not translated, and the reply names it with its cause. A feature that did nothing in the old assembly (suppressed, or failed by the old regeneration) and is not translated is left out with a note. An embedded part or assembly whose translation stops is in its assembly as far as it went. The exploded view, which moves what all features placed, is translated where the features are translated to their end, and left out with a note otherwise. A rolled-back assembly, an invalid document or an exploded offset that cannot be represented refuses the whole file. This includes a missing location, two offsets for the same Body of one occurrence and an offset with rotation.

The translation is checked by solving the translated assembly mate by mate: every mate holds at the translated poses (the solve moves no component beyond the constraint resolution, [mates.md](mates.md)). A mate that does not hold ends the translation before it, not a silently different assembly. The earlier application computed the degrees of freedom of its components for its tree and stored none, so they are not compared.

Where the new behaviour differs from the old (documented for the user's release notes, not reproduced): the old solver moved the first reference's component of each mate, mate after mate, so that a later edit could move other components than the new minimal-motion solve moves; at the translated poses both agree. The old BOM counted lumps (above). The old automatic explode was centred on the box of all bodies; the new spread is centred on the box of the occurrences it moves, which is the same where it moves all.

## Tests

Unit tests per public function of `pm-assembly`, each normal case and each special case its description names:

- `Pose::new` (rigid and proper accepted; a reflection and a scale rejected), `then`, `inverse` (composition and inverse against `Transform`).
- `AssemblyDocument::insert_component` (a new definition; bytes of a content the document has reuse its definition; an assembly file whose part the document has reuses that part's definition, so a part shared by two sub-assemblies is one definition; a definition that reaches the root is refused; instance numbers count per definition and are not reused after a delete).
- `AssemblyDocument::make_independent`: the component has a new definition of the same content; an edit of it leaves the other components of the old definition as they were; its mates still resolve. Editing two definitions to the same content merges nothing.
- The last use of a definition deleted removes the definition; undo brings it back.
- `OccurrencePath` and `OccurrenceReference::resolve`: a face of a top-level component; of a component two levels down (the pose is the composition, outermost last, checked against applying the poses one by one); a lost component name; a suppressed component on the path; a reference into a pattern instance and into a mirrored component.
- File round trip: write, read, write gives the same bytes; a pose that is not rigid is rejected; a cycle of definitions, a missing definition and an unused definition are rejected; a part used at three levels is stored once; two definitions of the same content stay two.
- Component pattern: the instance poses against the feature pattern's motions for the same layout (one function); a seed moved moves its instances; skipped instances are absent.
- Mirrored component: the pose is proper; every point of the mirrored occurrence is the reflection of the seed's point, for planes through the origin of the definition and away from it, parallel to its Right plane and oblique to it; two mirrors of one definition across different planes share one derived definition.
- Exploded view: step order, nesting (a step on a sub-assembly moves its components), a body step moves only that body, the spread against the old formula for a step of all occurrences.
- BOM: the three structures on a nested assembly with a part used at two levels, which is one row with the occurrences of both levels; suppressed occurrences not counted; mirrored definitions as rows of their own.
- Edit in context: a sketch plane taken from another occurrence's face is a fixed plane in the part's coordinates; Update In-Context after moving that occurrence moves the plane; a lost source keeps the value.
- Edit in context, sketches: every edge and vertex of a part with every kind of curve, taken from a component at random poses, lies where the component itself has it, before and after an update; every kind of derivation gives what the same derivation gives in a sketch of the part when the part contains the object itself; the cases of the tables above, each once; undo, redo and the file keep the links, and a refusal changes nothing.

Assembly tests (the counterpart of the part tests): the five old assemblies translated; for each, the counts (components, definitions, mates), every mate holding, the degrees of freedom per component, the total volume and centroid of all occurrences (`MassProperties::combined` of the transformed properties) against the old application's values, the exploded poses of the two old exploded views, and the BOM quantities. A synthetic assembly of 300 components (60 definitions) for the costs: open, one solve, one drag frame.

What the user should check: the instance numbering after deletes; the poses of a mirrored component (opposite hand) across a plane not through the origin; component pattern instance poses with the axis on a moving component; the BOM quantities of the three structures on a nested assembly; the shown poses of an exploded view with nested steps; the total mass properties of an assembly.

## Not part of this design

Each of these is left out, and none is needed to open a file of the corpus. Each would be an addition to this design, not a change of its principle.

- **Flexible sub-assemblies.** The earlier application placed a nested assembly as one rigid body, and so does this design. Flexible would be a flag of the component, not of the definition (the same sub-assembly rigid in one place and flexible in another): the free components of that occurrence become unknowns of the parent's solve, with the sub-assembly's mates as equations on them, the stored poses inside staying those of the sub-assembly's own definition.
- **Insert Part into a part** (a derived part). The earlier application allowed `insertPart`, and mates between bodies, in a part; no file of the corpus does this. It would be a part feature of its own, the bodies of another part's final state copied with their names under the feature; until it exists such a part is `Unsupported` in translation.
- **Smart mates** on insert and drag (a face dropped on a face proposes a mate).
- **In-context ends of features** ("up to a face of another component"). It needs a feature end at a surface held as a value. The in-context sketch plane and converted curves, which are what the earlier application had, are in.
- **Assembly reference geometry** beyond the base planes (planes and axes on faces of components, layout sketches). Such a plane depends on poses and would be a derived object of the solve.
- **A mirrored component as a moved copy of the same definition,** for a part that is its own mirror image, instead of an opposite-hand definition.
- **Assembly features** (cuts across components) and configurations.

## Open points

None. Decided at the sign-off:

- **The physical material is a design of its own, after this one.** The kernel has optical looks only, and the mass properties take a density with the request. Mass and material in the BOM and the mass properties of an assembly need a material per part with a density (the earlier application had one: steel, stainless, aluminium, brass, copper, titanium, ABS, PLA, nylon, POM, rubber, oak). It is designed for parts first; no assembly of the corpus fails to open without it, and the BOM shows volumes until it exists.

What the draft asked beyond this is decided in the text: every definition is stored in the file ("Cases: where a definition comes from"); instance numbers are stored and never reused ("Names"); a new component is fixed ("New component"); the BOM counts occurrences ("Bill of materials").

## Links to add

- README.md, list of features: an entry "Assemblies" linking here, to [mates.md](mates.md) and to [interference.md](interference.md); the structure section: the crate `pm-assembly`.
- [pattern.md](pattern.md): component patterns use the same instance motions (section Patterns and mirrors of components here).
- [transform.md](transform.md): a component's pose is a rigid motion; moving bodies in a part stays the feature Transform.
- [performance.md](performance.md): the costs of opening an assembly and of a drag frame, once measured.
- The module documentation of the translator (`kernel/crates/fwpart/src/assembly.rs`): the rows of the table in Translation of old files.
