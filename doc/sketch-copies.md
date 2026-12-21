# Transform Sketch: move, copy and link sketches

This document specifies the feature Transform Sketch: it moves a sketch, or makes a copy of it that is a sketch of its own, or a linked copy that follows it, each placed by a translation and a turn about an origin the user picks, with handles to drag. Copy and Paste make a Transform Sketch too. It names what a copy takes over from its source, what it cannot take over, and what the user sees. How a sketch takes geometry from outside is in [sketch-outside.md](sketch-outside.md), the Surface Sketch in [surface-sketch.md](surface-sketch.md), the Transform of bodies in [transform.md](transform.md), the motion of Move Face, whose handles this feature shares, in [move-face.md](move-face.md). How the code is documented is in [writing-docs.md](writing-docs.md).

## Goal

1. **A feature like any other.** Moving or copying a sketch is a feature in the tree, Transform Sketch n, after the sketch: it is edited on its page, suppressed, moved in the tree, rolled back and deleted like every feature; deleting it takes back what it did.
2. **Move, copy, link.** One feature, three results: the sketch itself moves (Move), a copy appears that is a sketch of its own (Copy), or a linked copy appears that shows the geometry of its source wherever it lies (Linked copy).
3. **Exact geometry.** A copy and a linked copy have, in their own coordinates, exactly the geometry of their source: every point at the same coordinates, every curve the same curve, the same regions.
4. **A copy is a sketch.** A copy opens in the sketcher and is edited like every sketch; later changes of the source do not reach its geometry, and a copy with a placement of its own outlives its source.
5. **A linked copy follows.** A linked copy takes the geometry of its source at every regeneration; it is not edited itself, only where it lies.
6. **Handles, origin, preview.** The page shows handles to drag (arrows along three axes, squares across two, arcs about one), standing at an origin the user picks; the preview shows the result while the numbers change.
7. **What is not taken over is said.** What a copy cannot take over from its source is listed before it is made, and the user confirms it.
8. **The user understands a link.** The Result says in a sentence what each choice makes; the tree says of each Transform Sketch what it does and to which sketch.

## Principle

### 1. A Transform Sketch maps a sketch by a rigid motion

**Rule.** A Transform Sketch takes its source, a sketch of its input (a sketch feature, or a copy another Transform Sketch made), places the result in a frame F₀ (section 3), and applies the rigid motion T of its numbers: a turn by the angle θ about one axis of the motion frame M through its origin, then a shift t along the axes of M:

T(p) = R(p − o) + o + t, with o the origin of M, R the turn.

This is the motion of Move Face without its factor ([move-face.md](move-face.md)): the transform of a frame by a turn about one of its axes and a shift along them is one function in the code, which both features call. A scaling is no motion of a sketch: a frame has no size, and a scaled sketch would need its dimensions scaled with it ([transform.md](transform.md), D2).

**The motion frame M.** Its origin o is the origin of the transform: the point the user picks (the origin of the world, a vertex, a point of a sketch, a construction point), resolved in the input, or, where none is picked, the origin of F₀ (the origin of the sketch where it lies). Its axes are those of F₀ (x and y in the plane of the sketch, z its normal; for a 3D sketch the axes of its frame) or those of the world, as the user chooses.

**Handles.** The handles stand at o + t with the axes of M: an arrow along an axis changes that component of t, a square across two axes changes those two, an arc about an axis changes θ about that axis (the turn is about one axis at a time; an arc of another axis is offered while θ is 0). The kernel reports this frame with every preview (`Feature::manipulator`), as for Move Face; where the result lies on Faces it reports none, since nothing there moves. The page and the handles of the shift and the turn are one module of the UI, which Move Face uses too (it adds its factor).

### 2. The three results

| Result | What the feature does at regeneration | Name of what it makes |
|---|---|---|
| Move | the sketch of the source in the state is replaced by its image: its frame becomes T(F), its geometry in the frame stays (`State::move_sketch`) | none: the sketch keeps its name and the names of all its objects; features after it see it moved, features before it as it was |
| Copy | its own sketch (taken over from the source when the copy is made, edited in the sketcher since) is placed in T(F₀), solved and joins the state | the copy is named after the feature, Transform Sketch n, and every object in it Transform Sketch n / … |
| Linked copy | the content of the source as the input has it is taken over (section 4), named after the feature, placed in T(F₀) without solving, and joins the state | the same |

A Move of a sketch on Faces (a Surface Sketch) that moves it fails: it lies on its Faces, which do not move with it (`Parameter.SketchOnFaces`). A Move places nothing else: its placement is where the source lies (section 3).

Turning a Copy into a Linked copy on its page drops the copy's own sketch; turning a Linked copy or a Move into a Copy takes the source over as the input has it then.

### 3. Where the result lies before the motion

| Placement (F₀) | Copy | Linked copy | Move |
|---|---|---|---|
| where the source lies: the frame of the source in the input (on Faces: the source's Faces, laid flat as it lies on them) | yes | yes | the only placement |
| a plane: a base plane, a construction plane or a planar Face, flipped or not | a sketch in a plane | the same | – |
| Faces that are not planar, with the origin where the user picked the first: the copy lies on them as a Surface Sketch, with their boundary | a sketch in a plane | the same | – |
| the space of the part (the world frame) | a 3D sketch | the same | – |

A copy lies in the space of its source: a 3D sketch only in space or where it lies, a sketch in a plane not in space (`Parameter.CopySpace`). On Faces the motion must move nothing (`Parameter.SketchOnFaces` otherwise): the Faces place the copy.

Where the source lies, the copy follows the source when the source moves: F₀ is read from the input at every regeneration, as every feature reads its input. Its geometry is its own.

**What needs the source.** A move and a linked copy need their source at every regeneration, and a copy that lies where its source lies takes its place from it. A copy with a placement of its own has its sketch and its place: it does not resolve its source (`TransformSketchFeature::needs_source`) and regenerates also where the source was removed. A copy keeps its reference to its source while its page changes anything but the sketch and the result, so it is moved and placed elsewhere also when the source is gone, and never loses what was drawn in it.

**Where a result starts.** The page starts a copy where it needs nothing of its source: in the base plane or the construction plane its source lies in, or in space as its source. These places do not change after the source was drawn, so the copy lies on its source. It starts where the source lies in every other case: a Face may have changed since the source was drawn on it, and a source moved by a Transform Sketch lies in no plane of the part. A move and a linked copy start where their source lies. Another sketch or another result on the page starts anew as long as the placement is the one it started with; a placement the user chose stays.

### 4. What a copy takes over and what it cannot

A copy lies elsewhere than its source, or later in the history. What the sketch takes from outside itself would yield something else there; taking it over would change the geometry. So a copy takes over only what belongs to the sketch itself and to the part (`Sketch::copy_content`):

| Of the source | In the copy | Said before |
|---|---|---|
| points, entities, constraints, dimensions, labels, texts, the planes of the frame of a 3D sketch | taken over, renamed | – |
| expressions of dimensions (variables of the part) | taken over | – |
| a derivation (Convert, Offset, Intersection, Silhouette, Plane) | **held**: it keeps what it yields now, where it lies now, fixed, and has no sources anymore; constraints on it stay | yes, with its kind and its sources |
| the boundary of the Faces of a Surface Sketch | **removed**: constraints on it are removed; a point of it that an entity of the user ends on becomes a point of the user where it is. A copy on Faces gets the boundary of its own Faces | yes, with the constraints removed |
| the places of the points on the Faces of a Surface Sketch | not taken over: on Faces, the copy takes the places of its points on its own Faces from where they lie | – |
| a point or an entity on another turn of a Surface Sketch | **broken**: a copy point becomes a point of the user where it is; a copy entity is removed with the constraints on it | yes, with the constraints removed |

**Renaming.** Every name of an object of the source names the same object of the copy: the source's own name is replaced by the copy's wherever it occurs in the name, as an owner, as a creator and as the feature of a link (`Name::renamed`). The counters are taken over, so that the next line of the copy is numbered after the last of the source.

**Held derivation.** A held derivation is a derivation without sources: it yields what it yielded when it was held, unchanged, at every regeneration; the user can remove it as any derivation, but not change it (`Sketch.Held`).

A linked copy takes the geometry its source has at every regeneration, the yield of every derivation included; what it does not take is what belongs to where the source lies, the boundary and the relations across turns of a Surface Sketch. These are said before a linked copy is made, too.

### 5. The page and the commands

**Transform Sketch** (Sketch panel; the context menu of every sketch and of a copy or a linked copy) opens the page of a new Transform Sketch of the selected sketch, Result Move; Result Copy for a sketch that lies on Faces, which does not move. The page has, from top to bottom:

1. **Sketch:** the source, picked in the tree or by a curve or region in the 3D view.
2. **Result:** Move, Copy or Linked copy (no Move for a sketch on Faces), as buttons with icons and names, and under them the sentence of the chosen one:
   - *Move:* "Moves {sketch} itself. The features after this one use it where it is moved to."
   - *Copy:* "Makes a new, independent sketch with the geometry and dimensions of {sketch}. You edit it like any sketch; later changes to {sketch} do not affect it."
   - *Linked copy:* "Makes a sketch that always shows the geometry of {sketch}: whenever {sketch} changes, it changes too. It cannot be edited itself; edit {sketch} instead."
3. **Not taken over** (Copy and Linked copy, only where there is something): the list of section 4, one sentence per fact, and the check box *Make the copy without them*; the page cannot be applied before it is checked, nor while the list is being asked for. It is asked where the feature takes its source anew: for a new one, and where the page changes the sketch or the result; a copy that keeps its sketch asks nothing.
4. **Placement** (Copy and Linked copy only): where the source lies, on a plane or planar face, on faces, or in space (the choices of the source's space; all of them for a copy where nothing tells it anymore, since its source is gone). A copy that lies where its source lies says that it takes its place from it.
5. **Origin:** the point the handles stand at and the turn is about (none: the origin of the sketch), and the axes: those of the sketch or of the world.
6. **Motion:** the shift along the three axes and the angle of the turn with its axis; the handles change the same numbers. Where the result lies on Faces, origin and motion give way to the sentence that the Faces place it; choosing Faces as the placement resets the motion.

**A copy on Faces** serves as the Surface Sketch it is: Split Line takes it, and Extrude raises its regions along the normals of its Faces ([surface-sketch.md](surface-sketch.md)), a linked copy as well. The features after it find its Faces by the feature that placed it, followed back from a copy that lies where its source lies.

The page is previewed as it changes: the sketch where it will lie is drawn as the ghost of the change (the kernel names a sketch that is new or lies elsewhere among the changed objects of the preview), beside its source; the handles stand where the kernel reports them.

**Copy** (Ctrl+C) puts the selected sketch on the clipboard of the application, with the number of the part. **Paste** (Ctrl+V, and on the Sketch panel) opens the page of a new Transform Sketch of it, Result Copy, on the plane the user points at (the one selected face or construction plane) for a sketch in a plane, else where a copy starts (section 3). The clipboard counts only in the part it was copied in, while the part has the sketch.

**In the tree** a Transform Sketch has its icon and, after its name, what it does: *(moves Sketch 1)*, *(copy of Sketch 1)*, *(follows Sketch 1)*, with the sentence of its Result as the tooltip. A double click opens its page. Its context menu offers *Edit sketch* for a Copy, which opens the copy in the sketcher, and *Copy*, *Hide* and *Show* for a copy or a linked copy.

## Cases and errors

| Case | Result |
|---|---|
| the source is not in the input (behind the rollback marker, after the feature) | the list of what a copy does not take over is refused: `Reference.NotInInput`; the feature fails with `Reference` |
| the source of a move, of a linked copy or of a copy that lies where its source lies is removed or suppressed | the feature fails: `Reference.Lost`; a copy is placed on its own on its page and keeps its sketch |
| the source of a copy with a placement of its own is removed or suppressed | the copy stays as it is |
| the source is no sketch | `BadRequest` |
| a Move or a copy of a Surface Sketch where it lies, with a motion that moves it | `Parameter.SketchOnFaces` |
| a copy on Faces with a motion that moves it | `Parameter.SketchOnFaces` |
| a 3D sketch onto a plane or Faces, a sketch in a plane into space (of a copy the space of its own sketch counts) | `Parameter.CopySpace` |
| a Move placed elsewhere than where the source lies | `BadRequest` |
| a shift or an angle that is not finite | `Parameter.MotionUndetermined` |
| the origin is no point | `Reference` with `WrongKind`, as every point choice |
| a Linked copy or a Move opened in the sketcher | `BadRequest`; the UI does not offer it |
| a held derivation given another kind (e.g. another offset distance) | `Sketch.Held`; the UI does not offer it |
| copy and source in the same place | allowed: two sketches on each other |

## Data

- `TransformSketchFeature { header, hidden, source: Reference, result: SketchResult, placement: TransformPlacement, origin: Option<PointChoice>, axes: MotionAxes, motion: SketchMotion }` with `SketchResult::{Move, Copy(Arc<Sketch>), Link}`, `TransformPlacement::{Source, Plane { choice, flip }, Faces { faces, origin }, Space}`, `MotionAxes::{Sketch, World}`, `SketchMotion { shift, axis, angle }`. Its numbers are `FeatureParameter::Vector(axis)` for the shift and `Angle`, driven by expressions like every number.
- `Derivation::held`: true for a held derivation, which has no sources; `Sketch::live_derivations` are the others, which regenerate.
- The sketcher edits the sketch of a feature that has one to edit (`Feature::edited_sketch`, written back with `Feature::set_edited_sketch`): a sketch feature, or a Transform Sketch with the result Copy. A copy that was not computed opens where its feature lays it (`Feature::edited_sketch_placed`). The drivers reach the dimensions of a copy as those of a sketch: the expressions are taken over with it.
- Regeneration shares the steps of a sketch feature: placing, deriving every live derivation and solving (`solved_entry`). The motion is `Frame::pivot_motion` in `pm-geometry`, which Move Face uses as well.
- A copy keeps its sketch as it was taken over or edited. Laid on Faces before it was edited there, it gets the boundary of its Faces at every regeneration (`SketchContent::on_faces`); placed in a plane with a boundary it still holds, it is taken off its Faces with its derivations live (`Sketch::off_faces`).
- File: a new kind `TransformSketch`, and a derivation `held` (not written where false, and a file without it reads as false). An older kernel refuses a file with either. The file version stays 1.
- Protocol (version 104): `FeatureSpec::TransformSketch { source, result, placement, origin, axes, motion }` (the copy's sketch is not sent; the sketcher opens it), the request `SketchCopyLosses { source, link }` with the reply of the losses (`CopyLossView`), and `SketchDerivationView::held`.

## Open points

1. **Paste into another part.** The clipboard holds a sketch of the part it was copied in; pasting into another part would take over no variable and needs the content to travel with the clipboard.
2. **Paste from the 3D view.** The context menu of a plane or a face does not offer Paste: the placements of that menu are features placed on the object alone, which know nothing of the clipboard.
3. **Scaling a sketch** ([transform.md](transform.md), D2).

## History

The first design put a list of moves into the placement of every sketch and made a copy a sketch feature of its own or a separate Linked Sketch feature. It was rejected: a move could not be found or removed as a step of the part, the page had no handles, no preview and no origin to turn about. The Transform Sketch keeps the copy machinery of that design (the content of a copy, held derivations, renaming, the list of what is not taken over) and makes moving, copying and linking one feature in the tree.
