# Rib: material between a sketched chain and the body

Status: draft, not signed off.

This document specifies the feature Rib: an open chain of a sketch (a line, a polyline, an arc, a spline) grows in the plane of its sketch to one side until the bodies close it off, as a slab of a thickness about that plane, and is added to the bodies. The wall of a contour that Extrude and Revolve sweep is specified in [thin-features.md](thin-features.md); the operations the Rib reuses (the prism of a profile, the cut of a tool at bodies, Add) are those of Extrude ([extrude-start-draft.md](../extrude-start-draft.md)). How the code is documented is in [writing-docs.md](../writing-docs.md).

## Goal

1. Old part files with a `rib` feature open with the same solids: the tutorial parts `tut-bracket`, `tut-cupRibs` and `tut-shelledRib`, the fixtures `rib-across-dome-key-opening` and `shell-lofted-handle-widened-133134`, and the real parts `hair-dryer-shell-left` and `hair-dryer-shell-right`. Today the translator has no translation for `rib` (a test asserts that it is unsupported).
2. A user sketches a diagonal line in the middle plane of an L-bracket, picks it, chooses Rib with 6 mm and gets the triangular gusset between the two legs, whether the line ends exactly on the legs, short of them or beyond them. The same with a polyline, an arc or a spline, several lines in one sketch, and a part of several bodies.
3. One rule decides where a rib ends; where the bodies do not close it off, the feature fails with an error that names the chain, instead of adding a slab that runs out of the part.

## Principle

### 1. A rib fills the space between its chain and the bodies

**The rib of a chain is the material on one side of the chain, in the plane of its sketch, up to the bodies, in a slab of the thickness about that plane.** Formally:

1. **The chain** is a contour of the chosen curves (`Sketch::contours`): an open chain runs as its path runs, a closed one counterclockwise. Its front lies right of it seen from +z, as for every contour (the module of `Sketch::contours`, [thin-features.md](thin-features.md), section 1).
2. **The material side** is the front of the chain, or its back with `flip`.
3. **The extended chain** is an open chain continued at both ends along its tangents there, straight; a closed chain is its own extension.
4. **The growth area** is the part of the plane on the material side of the extended chain, within the reach: a rectangle in the plane of the sketch that contains the bodies of the scope (their box seen along the normal of the sketch) and the chain, grown by `THROUGH_ALL_MARGIN` on every side. An extended chain that does not cross itself divides the rectangle into two parts; the growth area is the one on the material side.
5. **The slab** is the growth area swept across the plane of the sketch by the thickness (`ThinWall` of [thin-features.md](thin-features.md), here about the plane: front along the normal of the sketch, back against it; `Symmetric(t)` by default).
6. **The rib** is every piece of the slab outside the bodies that borders the chain: of the slab minus the bodies of the scope, the pieces with a face swept from the chain.
7. **Every such piece must be closed off by the bodies:** it has no face swept from the boundary of the rectangle. A piece that reaches the rectangle is not bounded by the bodies on the material side, and the rib fails.
8. **The result** is the bodies of the scope united with the ribs of all chains (`ToolOperation::Add`).

The rectangle plays no part in a rib that succeeds: its boundary lies outside every body by the margin, so a piece bounded by the bodies never reaches it, and a piece that is not bounded by them always does. The result is the same for every rectangle that contains the bodies and the chain.

**Why the extension is straight.** The extension must leave the rectangle from every end, so that the extended chain divides it into two parts; a straight ray leaves every bounded rectangle, the circle that continues an arc may never leave it. The continuation of a wall ([thin-features.md](thin-features.md), section 2) is another thing: it continues an offset to its neighbour within a corner. The earlier code base extended ribs straight as well.

### 2. Table of cases

| Case | Rib | Follows from |
|---|---|---|
| a line whose ends lie on two faces of the body (the gusset of `tut-bracket`) | the area between the line and the body, a triangle in an L | rib, closed off |
| a line that ends short of the body | the extension reaches the body; the rib covers the extension too | extension |
| a line that runs into the body | the part of the slab inside the body goes with the subtraction; the part outside is the rib | rib |
| a line that crosses an opening of the body (a hole, a gap) on its material side | the area runs out through the opening to the rectangle: fails `RibOpen` | closed off |
| a line beside the body, the material side away from it | the area reaches the rectangle: fails `RibOpen` (the user flips the side) | closed off |
| the chain lies inside the body on its material side | nothing borders the chain: fails `RibWithin` | rib |
| a line through the body that leaves several pieces along it | every piece that borders the chain is the rib, each closed off | rib |
| the rib meets several faces, several bodies of the scope | one rib, closed off by all of them; Add unites them | rib, result |
| a polyline, an arc, a spline, a tangent chain | the same; the chain bounds the rib as it is, exactly | rib |
| a closed chain (a circle in a cup) | the growth area is its inside (back) or the rest of the rectangle (front); a ring between a circle and a wall around it | rib, closed chain |
| several chains in one sketch | a rib per chain, their union; chains that cross give ribs that cross | rib per chain, result |
| the extended chain crosses itself within the rectangle (a hook whose extension runs through its own chain) | the chain has no two sides: fails `ExtensionCrosses` | step 4 |
| three curves at one point | fails `NotAChain` | step 1 |
| an empty scope; a sheet in the scope | fails `EmptyScope`, `NotSolid` (exist) | step 4, result |
| a thickness not above 0 | fails `LengthNotPositive` (exists) | step 5 |
| a Surface Sketch or a 3D Sketch | fails `PlanarOnly` (exists) | the plane |
| `flip` | the other side | step 2 |
| thickness to one side, symmetric, two sides | the slab from −b to f along the normal | step 5 |

There is no special case.

### 3. Names

The Rib is a feature of its own, token `Rib` (the next free value of `Token`, appended and assigned when it is built, since other features designed beside it also take new tokens). Its faces follow from the table of the swept cells of a profile, unchanged (`cell_name` in the tool module):

| Object in the plane | Its name | Face of the rib |
|---|---|---|
| a piece of entity E of the chain | E | `Side(E)`: the face of the rib along the chain, across the plane |
| the extension at the end point P | P, the point of the sketch | `Side(P)` |
| a side of the rectangle | `Boundary(entities)`, made by the sketch, the same for all four sides | none: a rib with such a face fails |
| — | — | `Start(entities)` and `End(entities)`: the faces of the slab parallel to the plane, behind and in front of it, the entities of the chain sorted |

The faces where the rib meets the bodies vanish in the union; the faces of the bodies that the rib divides are pieces of their faces, named by the namer. The edge between `Side(E)` of two pieces of the chain and the edges at the end points are named by the namer from their faces. No name depends on the thickness or on where the rib meets the bodies.

### 4. Failures

| Case | Error | Objects and data |
|---|---|---|
| a piece of the rib reaches the rectangle | `ParameterError::RibOpen` | the entities of the chain |
| no piece borders the chain | `ParameterError::RibWithin` | the entities of the chain |
| the extended chain crosses itself | `SketchError::ExtensionCrosses` | the entities of the chain |
| a thickness not above 0 | `ParameterError::LengthNotPositive` (exists) | the thickness |
| an empty scope, a sheet in it | `ParameterError::EmptyScope`, `NotSolid` (exist) | — |
| three curves at a point; a piece below the minimum size | `SketchError::NotAChain`, `BelowMinimumSize` (exist) | the curves |
| the sketch is not planar | `SketchError::PlanarOnly` (exists) | the sketch |
| the curves lie in different sketches | `ParameterError::ProfileFromDifferentSketches` (exists) | the sketches |

## Feature definition

### Parameters

`RibFeature` in `pm-features` (new module `rib`):

| Parameter | Type | Meaning | Range |
|---|---|---|---|
| `profile` | `Vec<Reference>` | the curves of one planar sketch | at least one |
| `wall` | `ThinWall` | the thickness about the plane of the sketch: front along its normal | every thickness > 0 |
| `flip` | `bool` | the material side is the back of the chain instead of its front | — |
| `scope` | `Vec<Reference>` | the solids the ribs are added to and that close them off | at least one |

Lengths in mm. Invariant: at least one reference of the profile; established by `RibFeature::new` (`assert!`). The thickness and the scope are checked when the feature regenerates, so that the parameters of a page can be invalid while the user types.

### References

- **Profile:** curves (entities) of one sketch, resolved with `Need::Many` to `EntityKind::SketchEntity`, as the curves of a surface profile (`resolve_profile`); regions are not taken (a region has no open side to grow from).
- **Scope:** bodies, resolved as the scope of `ToolOperation::Add`.
- **Regeneration on a change of a reference:** every regeneration resolves them again; a moved line moves the rib; a reference that does not resolve fails as for Extrude (`FeatureError::Reference`). A curve added to the sketch later is not part of the rib until the user picks it (open point 3).

### Suppression, rollback, copies

- **Suppression and rollback:** as for every feature: a suppressed Rib does nothing; rolling back before it removes its effect from the state.
- **Mirror and pattern of features:** the sketch of a mirrored copy keeps its content in its own coordinates with the normal reversed (as for Extrude), so the material side, a side in the plane, stays; the thickness about the plane changes sides: `RibFeature::reflect` exchanges front and back of a `ThinWall` (`Front(t)` ↔ `Back(t)`, `TwoSides { front, back }` ↔ `TwoSides { back, front }`, `Symmetric` stays). A pattern moves the sketch and changes nothing.

### Protocol and file

- `pm-protocol`: `FeatureSpec::Rib { profile, wall, flip, scope }` with `ThinWallSpec` of the thin features.
- `pm-api` file: `FeatureFile::Rib { name, suppressed, profile, wall, flip, scope }`, `wall` as `ThinFile`; the mapping spec ↔ feature and the session commands as for every feature.
- `pm-naming`: `Token::Rib`, the next free value when it is built.

## Algorithm

`RibFeature::regenerate(&self, ctx) -> Result<(), FeatureError>`:

1. **Profile:** the curves resolved, all of one sketch (`resolve_profile`, kinds of a surface without regions); the sketch must be planar (`SketchError::PlanarOnly`).
2. **Scope:** resolved (`ToolOperation::resolve_scope` of `Add`); `EmptyScope`, `NotSolid`.
3. **Thickness:** `ThinWall::distances` → (f, b), every thickness above 0 (`positive`, shared with Extrude; `LengthNotPositive`).
4. **Chains:** `Sketch::contours(&[], entities)`.
5. **Reach:** the box of the bodies of the scope in the coordinates of the sketch (`Body::bounding_box` with the transform into the frame of the sketch), united with the boxes of the chains (`SketchContour::bounding_box`), its x and y grown by `THROUGH_ALL_MARGIN`: the rectangle.
6. **Per chain:**
   1. **Growth area:** `SketchContour::beside(side, rectangle)` (pm-sketch, below): a `SketchProfile`, its segments named after the entities of the chain, the end points (extensions) and `Boundary` (the sides of the rectangle).
   2. **Slab:** the prism of the growth area from −b to f along the normal of the sketch (`prism`, shared with Extrude: `swept_tool` with `ToolMotion::Extrude`); its faces `Side(E)`, `Side(P)`, `Side(Boundary…)`, `Start(entities)`, `End(entities)`.
   3. **Subtraction:** the slab minus copies of the bodies of the scope whose boxes meet it, one boolean (`BoolOp::Subtract`), as the outside of a tool in `cut_at_bodies`; that part of `cut_at_bodies` becomes a function both call.
   4. **Rib:** of the pieces, those with a face whose name is `Side(E)` for an entity E of the chain; the others are removed. None: `RibWithin`. A kept piece with a face named after a side of the rectangle: `RibOpen`.
7. **Result:** `ToolOperation::Add(scope).apply` with the ribs of all chains as the tools.

`SketchContour::beside(&self, side: ContourSide, within: Box2) -> Result<SketchProfile, SketchError>` (pm-sketch, module `wall` of [thin-features.md](thin-features.md), which holds the walls of contours):

1. **Extension:** an open contour continued at its start against its tangent there and at its end along its tangent, each a line from the end point to the boundary of `within`, named after the end point (`SketchContour::ends`). A closed contour has none.
2. **Loop:** for an open contour, the extended chain from the boundary of `within` to the boundary, then the boundary of `within` back to its start on the material side: against the direction of the chain for the front (so that the material lies left of the loop), along it for the back. For a closed contour, the contour itself (back), or the boundary of `within` counterclockwise with the contour clockwise inside it (front).
3. **Area:** the arrangement of the loop's curves, the areas the loop winds around at least once, joined into one profile: the machinery of `Sketch::walls` (the arrangement of named curves, the winding number, the profiles), unchanged.
4. **Crossings:** where the extended chain crosses or touches itself within `within` (a node of the arrangement on the extended chain that is not a joint of consecutive pieces), `ExtensionCrosses`: the chain has no two sides there.

`ContourSide` (pm-sketch): `Front | Back`, the side of a contour, front right of it seen from +z. The Rib chooses `Front`, or `Back` with `flip`.

### Tolerances

| Decision | Quantity | Helper and tolerance | `Within` |
|---|---|---|---|
| a thickness above 0 | a parameter as given | `compare_exact` against 0 (`positive`) | — (exact) |
| the rectangle | boxes | box arithmetic and `THROUGH_ALL_MARGIN`, a named constant of the tool module, measured for Extrude through all | — (no comparison) |
| the direction of an extension | the unit tangent at the end point | from the curve, no comparison | — |
| the extended chain crosses itself | positions | the arrangement, `LINEAR_RESOLUTION` | a touch within the resolution is a node of the arrangement and fails `ExtensionCrosses`: the sides are not two within the resolution |
| the end of an extension on the rectangle | a ray against a side of a box | the crossing of a line with the sides, in closed form; the ray starts inside the rectangle by its margin | — (always crosses) |
| which pieces border the chain, which reach the rectangle | names of faces | `Name` equality | — (exact) |

### New and changed, by crate

| Crate | What |
|---|---|
| `pm-naming` | `Token::Rib` |
| `pm-sketch` | `ContourSide`, `SketchContour::beside`, `SketchError::ExtensionCrosses(Vec<Name>)` |
| `pm-features` | module `rib`: `RibFeature`; `Feature::Rib`; `ParameterError::RibOpen(Vec<Name>)`, `RibWithin(Vec<Name>)`; `positive`, `prism` and the subtraction of `cut_at_bodies` moved from the module of Extrude to the tool module and shared |
| `pm-protocol`, `pm-api` | `FeatureSpec::Rib`, `FeatureFile::Rib`, the mapping |
| `pm-testing` | the translation of `rib` |
| UI | the feature module `rib` |

## Contracts

`RibFeature::new(name, profile, wall, flip, scope)`: precondition at least one reference of the profile (`assert!`); no other check.

`RibFeature::regenerate(ctx)`:
- **Postconditions:** on success, the bodies of the scope united with the ribs; every face of a rib that remains is named `Side(E)`, `Side(P)`, `Start(entities)` or `End(entities)`.
- **Errors:** `FeatureError::Reference` for a curve or a body; `ParameterError::ProfileFromDifferentSketches`, `EmptyScope`, `NotSolid`, `LengthNotPositive { length }`, `RibOpen(entities)`, `RibWithin(entities)`; `FeatureError::Sketch` with `PlanarOnly`, `NotAChain`, `BelowMinimumSize`, `ExtensionCrosses`; `FeatureError::Operation` with the errors of the booleans. Codes and names, never text.
- **Cost:** below.

`SketchContour::beside(side, within)`:
- **Preconditions:** `within` contains the contour, with room around it (the caller grows it by a margin); the contour lies in a planar sketch.
- **Postconditions:** one profile; its area is the part of `within` on `side` of the extended contour; its outer loop counterclockwise.
- **Errors:** `ExtensionCrosses` with the entities of the contour; `BelowMinimumSize` for a piece of the boundary (e.g. an extension that ends within the minimum size of a corner of `within`, which the margin rules out for the chain itself).

`ContourSide`: no invariant.

## Costs

Per chain of n pieces:

- **Growth area:** the arrangement of n + 2 + 4 curves (the chain, two extensions, the sides of the rectangle): O(n log n) candidates, one intersection per candidate pair; one profile.
- **Slab:** a prism of n + 6 side faces and two caps.
- **Subtraction:** copies of the k bodies of the scope whose boxes meet the slab, one boolean; then a pass over the faces of every piece to read their names, O(faces).
- **Result:** one union of all ribs with the bodies of the scope.

So a sketch of c chains costs c subtractions and one union. The booleans dominate; the rest is O(n) per chain. Memory: the slab and the copies of the bodies live until the subtraction ends; the pieces that are not the rib are removed at once.

## UI

- **Feature module** `rib-feature.tsx` in the registry: `kind: 'rib'`, icon `rib`, label `token.Rib`, group `modify` (it changes bodies, as Hole), on the tab of the features of solids.
- **Fields:** the curves of the rib (`SelectionBox`, kinds `sketchCurve`; a pick toggles one curve), the bodies (`SelectionBox`, kinds `face`, the body of the picked face, as the scope of Extrude).
- **Section:** thickness (`MeasureField`, invalid on `Parameter.LengthNotPositive`), side of the thickness (`ChoiceField`: both sides, along the normal, against it, two sides, with a second thickness), material side (`CheckField` flip).
- **New feature:** the curves of the selection, or every curve of a selected sketch that is not construction geometry; the scope every solid of the part; `Symmetric(DEFAULT_THICKNESS)` (2 mm, imported from `thicken-feature.tsx`); `flip` false. Complete when it has a curve and a body.
- **Preview:** the result of the kernel (`ghostPreview`); the user sees the side the rib grows to and flips it there. The UI computes no geometry.
- **Command:** `rib`, enabled in the model with a solid, opens the page.
- **i18n keys** (English and German): `token.Rib`, `tip.rib`, `rib.section`, `rib.curves`, `rib.curvesHint`, `rib.bodies`, `rib.bodiesHint`, `rib.thickness`, `rib.secondThickness`, `rib.side`, `rib.side.symmetric`, `rib.side.front`, `rib.side.back`, `rib.side.twoSides`, `rib.flip`, `rib.flipTip`; errors `error.Parameter.RibOpen` (`{objects}`: the curves), `error.Parameter.RibWithin` (`{objects}`), `error.Sketch.ExtensionCrosses` (`{objects}`).

## Translation of old files

The old feature: `rib` with `sketch`, `thickness` (default 0) and `flip` (default false). The old regeneration (`feat_rib`) failed without a solid (`NothingToCut`), for a thickness not above 0 (`InvalidValue`) and for a sketch without open chains (`RibNeedsOpenSketch`); it took every open chain of the sketch (closed chains were left out), built per chain a band of a length `through_depth` on the material side of the chain extended straight at both ends, thickened it by ±t/2 about the plane, subtracted the solid, kept the piece that contains a probe next to the middle of the first segment, and failed with `RibNoContact` where that piece reached the far side or the ends of the band; on `RibNoContact` it tried the other side of the chain; then it added all pieces to the solid.

| Old | New |
|---|---|
| `rib` | Rib |
| `sketch` | references to the curves of the open chains of the sketch that are not construction geometry (`curves` in the translator, without the curves of closed chains) |
| `thickness` | `ThinWall::Symmetric(thickness)`; 0 or missing: the old regeneration failed (`after`), the feature is suppressed or left out as every failed old feature |
| `flip` and the side the old regeneration took | `flip` per chain, from the `located` block (below) |
| the solid | the scope: every solid of the kernel |

**Sides.** The old material side was left of the old direction of a chain (the order of its entities in the file), or right with `flip`, and the other one where that side found nothing. Which side was built is known only to the old regeneration. **The translator needs from the `located` block**, per rib and per open chain: a point of the chain and a point inside the piece the old regeneration kept (`located.ribs: [{ at: [x, y, z], inside: [x, y, z] }]`, the probe of the side it built). The translator finds the new chain through the first point and sets `flip` so that the material side contains the second (the side of the point against the chain at its foot, `side_within` of the vector to the point and the front normal; `Within` cannot occur for a point inside a rib of thickness above the resolution and fails the translation as a query error). Where the chains of one old rib need different `flip`, it becomes two Ribs, one per side, the second after the first. A failed old rib (`after`) is suppressed.

**Behaviour that differs from the old one:**
- **No change of side.** The old rib took the other side where the chosen one found nothing; the new one fails with `RibOpen` (open point 1). The translation takes the side the old one built, so old files do not see the difference; `tut-bracket` is a case where the old regeneration changed the side.
- **Every piece along the chain.** The old rib kept the one piece that contains its probe (next to the middle of the first segment); the new one keeps every piece that borders the chain and requires each to be closed off. They differ only where the bodies cut the slab along the chain into several pieces; the old one then dropped the others, or failed where its probe lay inside the body.
- **Curves.** The old band was an offset of the chain by its length; where that offset failed (a spline, an arc whose offset vanishes) it swept the band across the chord. The new growth area is bounded by the chain itself and needs no offset.

## Tests

### Unit tests

`SketchContour::beside` (pm-sketch):
- A line through a rectangle: the two sides are the two parts of the rectangle, their areas add up to that of the rectangle (front plus back against the whole).
- A line ending inside the rectangle: the extensions reach its boundary; the names of the extensions are those of the end points.
- A polyline, an arc, a spline: the area against the area in closed form or by quadrature of the part of the rectangle on the side.
- A closed circle: back the disc, front the rectangle with the disc as a hole.
- A hook whose extension crosses the chain: `ExtensionCrosses`.
- The same chain with two rectangles of different size: the same area within the smaller one (the result does not depend on the reach as long as it contains the chain).

`RibFeature` (pm-features):
- An L-bracket with a diagonal line in its middle plane, ending on the legs, short of them and beyond them: in each case the volume of the triangle times the thickness, the faces `Side(E)`, `Start(entities)`, `End(entities)`; short of them also `Side(P)` on the extensions.
- The same with `flip` where the other side is open: `RibOpen`; with `flip` where both sides are closed (a line across a box): the other rib.
- A line inside the body: `RibWithin`. A line across an opening of the body: `RibOpen`.
- A cup with a circle in its floor plane, front: a ring rib out to its wall; back: a disc.
- Two crossing lines in a box: two ribs that cross, one union.
- A rib between two bodies of the scope: both united with it.
- `Front(t)`, `Back(t)`, `TwoSides`: the slab on the side the wall says; `reflect` exchanges front and back.
- Thickness 0 and negative: `LengthNotPositive`; empty scope: `EmptyScope`; a Surface Sketch: `PlanarOnly`.
- Regeneration after moving the line keeps the names of the faces of the rib.
- File round trip.

### Part tests (old files)

| Part | Rib | Expected volume (mm³) |
|---|---|---|
| `tut-bracket` | line (8, 40) → (50, 8), 6 mm, the old regeneration changed the side | 36269.87614 |
| `tut-cupRibs` | line, 1.5 mm | 10045.54062 |
| `tut-shelledRib` | line, 2 mm | 15535.638719 |
| `rib-across-dome-key-opening` | two ribs of one line each, 1.2 mm | the snapshot of the old part |
| `shell-lofted-handle-widened-133134` | lines | the snapshot of the old part |
| `hair-dryer-shell-left`, `hair-dryer-shell-right` | lines, no `flip` | the snapshot of the old part |

The tutorial volumes are those of `tests/tutorial-parts/expected.json` of the earlier code base, within 1 %.

## Open points

1. **No change of side (recommended).** The rib grows to the side the user chose and fails where that side is open. The alternative is the old behaviour as a rule: "the side that is closed off; where both are, the chosen one; where neither, fail". It is one rule and not a fallback, but it costs a second subtraction wherever the chosen side fails, and a rib then changes sides silently when an edit opens the side it had. The translation does not need it (it takes the side from the `located` block).
2. **The `located` block** needs per rib and chain the side the old regeneration built (`ribs: [{ at, inside }]`), written by the earlier code base when it locates a file (recommended). Without it, `tut-bracket` cannot be translated: the old side there is not the side of `flip`.
3. The UI's command takes every curve of a selected sketch, which covers the usual case.
4. **Closed chains: allowed (recommended).** They follow from the principle without a rule of their own (a closed chain is its own extension). The earlier code base left them out; the translation leaves them out as it did.
5. **Every piece along the chain (recommended)**, each closed off, rather than the one piece next to a probe as before: the probe was a point chosen by nothing in the geometry.
6. **Thickness to one side and two sides: offered (recommended)** with `ThinWall`, the type of the thin features, at no cost in the principle. The old files need `Symmetric` only.
7. **Draft** of the rib's faces across the plane: not part of this work. A draft would tilt the faces `Start` and `End` against the plane, toward the chain or away from it; that needs a neutral plane (the chain or the bodies) and is a principle of its own.
8. **A rib normal to the sketch:** not part of this work. It follows from the same principle with another growth: the wall of the chain ([thin-features.md](thin-features.md)) swept along the normal of the sketch to the material side, up to the bodies, every piece that borders the sketch plane closed off: a thin Extrude up to the next body. Whether the chain is extended in its plane as well is open.
9. **The straight extension (recommended)**, as the earlier code base did; the continuation along the circle of an arc may never leave the rectangle.

## Links to add

- `README.md`: an entry Rib in the list of features, with a link to this document.
- [thin-features.md](thin-features.md) links here; this document links to it.
- [extrude-start-draft.md](../extrude-start-draft.md): from the end up to the next body to open point 8 of this document (a rib normal to the sketch is a thin Extrude up to the next body).
