# Rib: material between a sketched chain and the body

Status: signed off, built. What the build corrected in this text is listed with its reasons in "Corrections made while building" at the end.

This document specifies the feature Rib: a chain of a sketch (a line, a polyline, an arc, a spline) grows in the plane of its sketch to one side until the bodies close it off, as a slab of a thickness about that plane, and is added to the bodies. The wall of a contour that Extrude and Revolve sweep is specified in [thin-features.md](thin-features.md); the operations the Rib reuses (the prism of a profile, the cut of a tool at bodies, Add) are those of Extrude ([extrude-start-draft.md](extrude-start-draft.md)). How the code is documented is in [writing-docs.md](writing-docs.md).

## Goal

1. Old part files with a `rib` feature open with the same solids. The corpus (640 part files, top-level features) has 11 ribs in 7 files: the tutorial parts `tut-bracket`, `tut-cupRibs` and `tut-shelledRib`, the fixtures `rib-across-dome-key-opening` and `shell-lofted-handle-widened-133134` (two ribs each), and the real parts `hair-dryer-shell-left` and `hair-dryer-shell-right` (two ribs each). Every one is a sketch of one line, with a thickness and without `flip`. Further ribs lie inside the parts an assembly inserts (`hair-dryer-housing`); they open with those parts. The translator translates `rib` from the side the old regeneration built (section "Translation of old files").
2. A user sketches a diagonal line in the middle plane of an L-bracket, picks it, chooses Rib with 6 mm and gets the triangular gusset between the two legs, whether the line ends exactly on the legs, short of them or beyond them. The same with a polyline, an arc or a spline, several lines in one sketch, and a part of several bodies.
3. One rule decides where a rib is; where the bodies close off nothing, the feature fails with an error that names the chain, instead of adding a slab that runs out of the part.

## Principle

### 1. A rib fills the space that its chain and the bodies enclose

**The rib of a chain is the space on one side of the chain, in a slab of the thickness about the plane of its sketch, that the chain and the bodies enclose.** Formally:

1. **The chain** is a contour of the chosen curves (`Sketch::contours`): an open chain runs as its path runs, a closed one counterclockwise. Its front lies right of it seen from +z, as for every contour (the module of `Sketch::contours`, [thin-features.md](thin-features.md), section 1).
2. **The material side** is the front of the chain, or its back with `flip`.
3. **The extended chain** is an open chain continued at both ends along its tangents there, straight, to the boundary of the reach; a closed chain is its own extension.
4. **The reach** is a disc in the plane of the sketch that contains the bodies of the scope and the chain: about the centre of the box of both, seen along the normal of the sketch, with half the diagonal of that box grown by `THROUGH_ALL_MARGIN` as its radius.
5. **The growth areas** are the areas into which the extended chain divides the reach (the arrangement of its curves and the boundary of the reach) that have a piece of the chain on their boundary and lie on the material side of that piece. An extended chain that does not meet itself divides the reach into two parts, and the growth area is the one on the material side.
6. **The slab** of a growth area is that area swept across the plane of the sketch by the thickness (`ThinWall` of [thin-features.md](thin-features.md), here about the plane: front along the normal of the sketch, back against it; `Symmetric(t)` by default).
7. **The rib** is every connected piece of a slab outside the bodies of the scope that borders the chain (it has a Face swept from a piece of the chain, not only from an extension) and is closed off (it has no Face swept from the boundary of the reach). A piece of the arrangement that lies on several curves (an extension that runs back along a segment of the chain) carries the names of all of them, and "swept from a piece of the chain" asks for a name of the chain among them ([thin-features.md](thin-features.md), "A piece of the arrangement that lies on several curves").
8. **A piece that borders the chain and is not closed off** is no rib: the bodies do not enclose it. It is left out, and the feature warns (`RibPartlyOpen`). Where no piece is a rib, the feature fails.
9. **The result** is the bodies of the scope united with the ribs of all chains (`ToolOperation::Add`).

The reach plays no part in a rib: its boundary lies outside every body by the margin, so a piece the bodies enclose never reaches it, and a piece they do not enclose always does. The result is the same for every reach that contains the bodies and the chain. It is a disc and not a rectangle, because a ray from inside a disc meets its boundary once and across it, never in a corner or along a side: a diagonal rib in a square part would end exactly in the corner of a rectangle.

**Why the extension is straight.** The extension must leave the reach from every end; a straight ray leaves every bounded reach, the circle that continues an arc may never leave it. The continuation of a wall ([thin-features.md](thin-features.md), section 2) is another thing: it continues an offset to its neighbour within a corner. The earlier code base extended ribs straight as well.

**Why the growth areas are areas of an arrangement.** The extension is a construction, and it must not decide whether a rib exists. A hook whose extension runs through its own chain, and an arc of more than half a turn whose two extensions cross, have an extended chain that divides the reach into more than two areas; "the material side" is still defined at every piece of the chain, and the areas on it are the growth areas. No such chain fails for its extension.

**Why an open piece is left out and does not fail the rib.** A sketched line that runs through a wall of a shelled part borders, beyond the wall, a piece of the slab that nothing encloses. The rib inside the part is what the user drew the line for, and it is the same rib whether the line ends in the wall, on its far face or a little beyond it; a rule that failed in the last case would make the result jump with the end of the line. The earlier code base built that rib too (it kept the one piece next to the middle of the first segment). The warning says that part of the chain is not enclosed. This differs from an Extrude up to the next body, which fails where part of its profile meets no face: there the profile is the user's exact shape, here the chain is a line the feature itself extends and trims. The user confirmed it at the sign-off (section "Open points").

**Not built:** a rib normal to its sketch (the wall of the chain swept along the normal up to the bodies: a thin Extrude up to the next body, with the chain extended in its plane), and a draft of the faces of a rib across its plane (the caps tilted about the chain as the neutral curve). No old file has either, and each needs a principle of its own.

### 2. Table of cases

| Case | Rib | Follows from |
|---|---|---|
| a line whose ends lie on two faces of the body (the gusset of `tut-bracket`, the ribs of `tut-shelledRib`) | the area between the line and the body, a triangle in an L | steps 5 to 7 |
| a line that ends short of the body | the extension reaches the body; the rib covers the extension too | step 3 |
| a line that ends inside the material of the body (`tut-cupRibs`) | the part of the slab inside the body goes with the subtraction; beyond the body only the extension borders the slab: no rib there | step 7 |
| a line that runs through a wall and ends outside the body | the rib inside; the piece beyond the wall borders the chain and is open: left out, warning `RibPartlyOpen` | step 8 |
| a line that crosses an opening of the body (a hole, a gap) on its material side, and nothing else is enclosed | fails `RibOpen` | step 8 |
| a line beside the body, the material side away from it | fails `RibOpen` (the user flips the side) | step 8 |
| the chain lies inside the body on its material side | nothing borders the chain: fails `RibWithin` | step 7 |
| a line through the body that leaves several enclosed pieces along it (two chambers) | every one is the rib | step 7 |
| the same, one chamber open | the rib in the closed chamber; warning `RibPartlyOpen` | step 8 |
| a line short of a partition, another wall behind the partition | the rib up to the partition; the space between the partition and the wall borders only the extension: no rib | step 7 |
| the rib meets several faces, several bodies of the scope | one rib, closed off by all of them; Add unites them | steps 7, 9 |
| a polyline, an arc, a spline, a tangent chain | the same; the chain bounds the rib as it is, exactly | step 5 |
| a closed chain (a circle in a cup), front | the reach without its inside; a ring between the circle and a wall around it | steps 3, 5 |
| a closed chain, back | its inside, less the bodies; where no body reaches into it, a piece that touches none: Add fails with `NoContact` (exists) | steps 5, 9 |
| several chains in one sketch | a rib per chain, their union; chains that cross give ribs that cross | steps 1, 9 |
| the extended chain meets itself (a hook, an arc of more than half a turn) | every area on the material side of a piece of the chain | step 5 |
| three curves at one point | fails `NotAChain` | step 1 |
| an empty scope; a sheet in the scope | fails `EmptyScope`, `NotSolid` (exist) | step 9 |
| a thickness not above 0 | fails `LengthNotPositive` (exists) | step 6 |
| a curve of a Surface Sketch; a curve of a 3D Sketch | fails `WrongKind` (a reference, as the curves of every profile that takes no faces); fails `ProfileInSpace` (both exist) | the plane |
| `flip` | the other side; the feature does not change sides on its own | step 2 |
| thickness to one side, symmetric, two sides | the slab from −b to f along the normal | step 6 |

There is no special case.

### 3. Names

The Rib is a feature of its own, token `Rib` (the next free value of `Token`, appended and assigned when it is built, since other features designed beside it also take new tokens). Its faces follow from the table of the swept cells of a profile, unchanged (`cell_name` in the tool module):

| Object in the plane | Its name | Face of the rib |
|---|---|---|
| a piece of entity E of the chain | E | `Side(E)`: the face of the rib along the chain, across the plane |
| the extension at the end point P | P, the point of the sketch | `Side(P)` |
| the boundary of the reach | `Boundary(entities)`, made by the sketch | none: a piece with such a face is no rib |
| — | — | `Start(entities)` and `End(entities)`: the faces of the slab parallel to the plane, behind and in front of it, the entities of the chain sorted |

Which pieces border the chain and which are closed off is read from these names: a piece of a slab keeps, on every face, the name of the face of the slab it is a piece of. For that the slab is built with the face along a line and the face along its extension apart, although they lie on one plane (the sweep of the slab is not merged, `Regeneration::merge_swept`). The ribs are merged after they are chosen: where a line ended short of the body, the face along it and along its extension becomes one face with both names, as every swept tool has it.

The faces where the rib meets the bodies vanish in the union; the faces of the bodies that the rib divides are pieces of their faces, named by the namer. The edge between `Side(E)` of two pieces of the chain and the edges at the end points are named by the namer from their faces. No name depends on the thickness or on where the rib meets the bodies.

### 4. Failures

| Case | Error | Objects and data |
|---|---|---|
| pieces border the chain, none is closed off | `ParameterError::RibOpen` | the entities of the chain |
| no piece borders the chain | `ParameterError::RibWithin` | the entities of the chain |
| a rib touches no body of the scope | `ParameterError::NoContact` (exists, from Add) | as Add reports it: the sources of the tool, here the entities of the chain |
| a thickness not above 0 | `ParameterError::LengthNotPositive` (exists) | the thickness |
| an empty scope, a sheet in it | `ParameterError::EmptyScope`, `NotSolid` (exist) | — |
| three curves at a point; a piece below the minimum size | `SketchError::NotAChain`, `BelowMinimumSize` (exist) | the curves |
| a curve of a Surface Sketch | `FeatureError::Reference` with `ReferenceError::WrongKind` (exists) | the index of the reference |
| a curve of a 3D Sketch | `ParameterError::ProfileInSpace` (exists) | the sketch |
| the curves lie in different sketches | `ParameterError::ProfileFromDifferentSketches` (exists) | the sketches |

Warning: `FeatureWarning::RibPartlyOpen` with the entities of the chain, where a piece that borders the chain is left out beside a rib.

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

- **Profile:** curves (entities) of one sketch, resolved with `Need::Many` to `EntityKind::SketchEntity` (`resolve_profile` with these kinds and `OnFaces::Refused`, as the curves of a surface profile); regions are not taken (a region has no open side to grow from), and neither are the curves of a Surface Sketch.
- **Scope:** bodies, resolved as the scope of `ToolOperation::Add`.
- **Regeneration on a change of a reference:** every regeneration resolves them again; a moved line moves the rib; a reference that does not resolve fails as for Extrude (`FeatureError::Reference`). A curve added to the sketch later is not part of the rib until the user picks it (decided at the sign-off, section "Open points").

### Suppression, rollback, copies

- **Suppression and rollback:** as for every feature: a suppressed Rib does nothing; rolling back before it removes its effect from the state.
- **Mirror and pattern of features:** the sketch of a mirrored copy keeps its content in its own coordinates with the normal reversed (as for Extrude), so the material side, a side in the plane, stays; the thickness about the plane changes sides: `RibFeature::reflect` exchanges front and back of a `ThinWall` (`Front(t)` ↔ `Back(t)`, `TwoSides { front, back }` ↔ `TwoSides { back, front }`, `Symmetric` stays). A pattern moves the sketch and changes nothing.

### Protocol and file

- `pm-protocol`: `FeatureSpec::Rib { profile, wall, flip, scope }` with `ThinWallSpec` of the thin features.
- `pm-api` file: `FeatureFile::Rib { name, suppressed, profile, wall, flip, scope }`, `wall` as `ThinFile`; the mapping spec ↔ feature and the session commands as for every feature.
- `pm-naming`: `Token::Rib`, the next free value when it is built.

## Algorithm

`RibFeature::regenerate(&self, ctx) -> Result<(), FeatureError>`:

1. **Profile:** the curves resolved, all of one sketch (`resolve_profile` with the kind `SketchEntity` and `OnFaces::Refused`): a curve of a Surface Sketch is refused (`ReferenceError::WrongKind`), curves of a 3D Sketch fail with `ParameterError::ProfileInSpace`.
2. **Scope:** resolved (`ToolOperation::resolve_scope` of `Add`); `EmptyScope`, `NotSolid`.
3. **Thickness:** every thickness above 0 (`ThinWall::check` of the thin features, `LengthNotPositive`); `ThinWall::distances` → (f, b).
4. **Chains:** `Sketch::contours(&[], entities)`.
5. **Reach:** the box of the bodies of the scope in the coordinates of the sketch (`bodies_box` with the transform `into` the frame of the sketch, each body boxed by `Body::bounding_box` in those coordinates), united with the boxes of the chains (`SketchContour::bounding_box`); the disc about the centre of its extent in x and y, with half the diagonal of that extent plus `THROUGH_ALL_MARGIN` as its radius.
6. **Per chain:**
   1. **Growth areas:** `SketchContour::beside(sketch, side, reach)` (pm-sketch, below): one `SketchProfile` per area, its segments named after the entities of the chain, the end points (extensions) and `Boundary` (the boundary of the reach).
   2. **Slab,** per area: the prism of the area from −b to f along the normal of the sketch (`prism`, shared with Extrude: `swept_tool` with `ToolMotion::Extrude`), its sides not merged (`SideFaces::Apart`); its faces `Side(E)`, `Side(P)`, `Side(Boundary…)`, `Start(entities)`, `End(entities)`.
   3. **Subtraction:** the slab minus copies of the bodies of the scope whose boxes meet it, one boolean (`BoolOp::Subtract`): `outside_solids` of the tool module, the step of `cut_at_bodies` that leaves the pieces of a tool outside all solids. The Extrude names every face of its copies after the end they make; the Rib gives no name, so the copies keep the names of the faces of the bodies.
   4. **Ribs:** of the pieces, those with a face that is a piece of `Side(E)` for an entity E of the chain border it (read through `Name::parts`, which gives the names a face carries, several where faces were merged); the others are removed. A face swept from a stretch that the chain shares with an extension carries one name today, that of the loop segment, which is the entity of the chain for the numbered entities and points of a sketch (the state in [thin-features.md](thin-features.md), "A piece of the arrangement that lies on several curves"). None: `RibWithin`. Of those, the ones with a face that is a piece of `Side(Boundary…)` are open and are removed. All: `RibOpen`. Some: the warning `RibPartlyOpen`.
   5. **Merging:** the faces of each rib side by side on one surface (`Regeneration::merge_swept`).
7. **Result:** `ToolOperation::Add(scope).apply` with the ribs of all chains as the tools.

`SketchContour::beside(&self, sketch: &Sketch, side: ContourSide, reach: &Circle) -> Result<Vec<SketchProfile>, SketchError>` (pm-sketch, module `wall` of [thin-features.md](thin-features.md), which holds the walls of contours); the sketch arranges the curves and creates the name of the boundary of the reach, `SketchContour::reach_boundary(sketch)`, which the Rib compares the faces of the pieces with:

1. **Extension:** an open contour continued at its start against its tangent there and at its end along its tangent, each a line from the end point to the boundary of the reach (the crossing of a ray from inside a circle with it, in closed form, `Vec2::line_meets_circle`), named after the end point (`SketchContour::ends`). A closed contour has none.
2. **Arrangement:** of the curves of the contour, the extensions and the circle of the reach, as named curves: the arrangement of the regions of a sketch, run on these curves (the rebuild of [thin-features.md](thin-features.md), "one arrangement for entities and for any named curves"), with its areas and, per area, the curves on its boundary with the side the area lies on (step 11 of the regions).
3. **Areas:** every area with a segment of the contour on its boundary that lies on `side` of that segment in the direction of the contour (the side of the bound, turned where the contour runs against its entity). Each area is one profile with its own loops; areas beside each other are not joined, because the curve between them is the extended chain.

`ContourSide` (pm-sketch, built with the thin features): `Front | Back`, the side of a contour, front right of it seen from +z, with the normal towards it (`ContourSide::normal`, and per segment `SketchContour::normals_towards`, which gives a `ContourFoot`: the distance of a point from the segment, its foot on it and the normal there). The Rib chooses `Front`, or `Back` with `flip`.

### Tolerances

| Decision | Quantity | Helper and tolerance | `Within` |
|---|---|---|---|
| a thickness above 0 | a parameter as given | `compare_exact` against 0 (`ThinWall::check`) | — (exact) |
| the reach | boxes | box arithmetic and `THROUGH_ALL_MARGIN`, a named constant of the tool module, measured for Extrude through all | — (no comparison) |
| the direction of an extension | the unit tangent at the end point | from the curve, no comparison | — |
| the end of an extension on the reach | a ray against a circle it starts inside by the margin | the crossing in closed form | — (always one crossing, across the circle) |
| nodes and areas of the extended chain | positions | the arrangement, `LINEAR_RESOLUTION` (unchanged) | as in the arrangement: an extension that touches the chain within the resolution is a node |
| the side of an area at a piece of the chain | the bounds of the area | from the tracing of the arrangement, no comparison | — |
| which pieces border the chain, which reach the boundary | names of faces | `Name` relations | — (exact) |
| where the slab meets the bodies | positions | the boolean, with its groups | as in the boolean |

The configurations in which the slab meets the bodies degenerately are the ordinary ones of a rib and are the boolean's to decide, not the feature's: the end of the chain exactly on a face (`tut-bracket`, `tut-shelledRib`), on an edge or at a vertex of a body. There the edge of the slab between `Side(E)` and `Side(P)` lies on a face of the body; the tests name each case.

### New and changed, by crate

| Crate | What |
|---|---|
| `pm-naming` | `Token::Rib`; `Name::parts` (the names a merged face carries, one for any other) |
| `pm-sketch` | `SketchContour::beside`, `SketchContour::reach_boundary`; `ContourFoot` as the result of `SketchContour::normals_towards`; `SketchSegment::travel_at` (`ContourSide` exists) |
| `pm-features` | module `rib`: `RibFeature`; `Feature::Rib`; `ParameterError::RibOpen(Vec<Name>)`, `RibWithin(Vec<Name>)`; `FeatureWarning::RibPartlyOpen`; `prism`, `moved_along`, `named_copy` and the subtraction of `cut_at_bodies` (`outside_solids`) moved from the module of Extrude to the tool module and shared; `SideFaces` (`Merged`, `Apart`) for `swept_tool`, `swept_body` and `prism`: whether the sides on one surface are merged at once (as before) or by the caller; `resolve_profile` takes the kinds instead of a `ProfileResult`; `bodies_box` takes the coordinates it boxes in; `add` shared |
| `pm-protocol`, `pm-api` | `FeatureSpec::Rib`, `FeatureFile::Rib`, the mapping |
| `pm-testing` | the translation of `rib`; `located_chain`, the chain nearest a located point, shared with the walls |
| UI | the feature module `rib` |

## Contracts

`RibFeature::new(name, profile, wall, flip, scope)`: precondition at least one reference of the profile (`assert!`); no other check.

`RibFeature::regenerate(ctx)`:
- **Postconditions:** on success, the bodies of the scope united with the ribs; every face of a rib that remains is named `Side(E)`, `Side(P)`, `Start(entities)` or `End(entities)`, or by two of them where faces on one surface were merged.
- **Errors:** `FeatureError::Reference` for a curve or a body; `ParameterError::ProfileFromDifferentSketches`, `EmptyScope`, `NotSolid`, `LengthNotPositive { length }`, `RibOpen(entities)`, `RibWithin(entities)`, `NoContact`; `ReferenceError::WrongKind` for a curve of a Surface Sketch, `ParameterError::ProfileInSpace` for curves of a 3D Sketch; `FeatureError::Sketch` with `NotAChain`, `BelowMinimumSize`; `FeatureError::Operation` with the errors of the booleans. Codes and names, never text.
- **Warnings:** `RibPartlyOpen { entities }`.
- **Cost:** below.

`SketchContour::beside(side, reach)`:
- **Preconditions:** the contour lies in a planar sketch and inside `reach`, apart from its boundary by more than the linear resolution (the caller grows it by a margin).
- **Postconditions:** the areas of the reach on `side` of a segment of the contour, each one profile with its outer loop counterclockwise; one profile for a contour whose extension does not meet itself, the part of the reach on `side` of it.
- **Errors:** `PlanarOnly` for a sketch that is not planar of its own (a 3D Sketch, a Surface Sketch; the Rib never asks for one); `Degenerate` for an end of an open contour whose curve has no tangent there; those of the arrangement (`IntersectionFailed`); `BelowMinimumSize` for a piece of the boundary of an area (two extensions that end within the minimum size of each other on the reach), with the sources of the contour for a piece of the circle.

`ContourSide`: no invariant.

## Costs

Per chain of n pieces:

- **Growth areas:** the arrangement of n + 3 curves (the chain, two extensions, the circle): O(n log n) candidates, one intersection per candidate pair; one area, more only where the extended chain meets itself.
- **Slab:** per area a prism of as many side faces as its boundary has segments and two caps.
- **Subtraction:** copies of the k bodies of the scope whose boxes meet the slab, one boolean; then a pass over the faces of every piece to read their names, O(faces). The slab reaches over the whole part in its plane, so the boolean meets every face of the bodies that the two caps of the slab cross: the cost of a section through the part, twice.
- **Result:** one union of all ribs with the bodies of the scope.

So a sketch of c chains costs c subtractions and one union. The booleans dominate; the rest is O(n) per chain. Memory: the slab and the copies of the bodies live until the subtraction ends; the pieces that are not the rib are removed at once.

## UI

- **Feature module** `rib-feature.tsx` in the registry: `kind: 'rib'`, icon `rib`, label `token.Rib`, group `shapes` (it builds from a profile, as Hole), on the tab of the features of solids.
- **Fields:** the curves of the rib (`SelectionBox`, kinds `sketchCurve`; a pick toggles one curve), the bodies (`SelectionBox`, kinds `face`, the solid of the picked face, `pickedSolid`, as the scope of Hole).
- **Section:** side of the thickness (`ChoiceField`: both sides, along the normal, against it, two sides, with a second thickness) and the thicknesses (`MeasureField`, invalid on `Parameter.LengthNotPositive`): the rows of the wall of a thin feature (`WallRows`), with the texts of the Rib; material side (`CheckField` flip). The thickness and the second thickness are numbers of the feature (`Thickness`, `SecondThickness`), as for the wall of a thin feature ([variables.md](variables.md)).
- **New feature:** the curves of the selection, or, where none is selected, every curve of a selected sketch that is not construction geometry (`sketchCurves` of the store); the scope every solid of the part; `Symmetric(DEFAULT_THICKNESS)` (2 mm, imported from `thicken-feature.tsx`); `flip` false. Complete when it has a curve and a body.
- **Preview:** the result of the kernel (`ghostPreview`); the user sees the side the rib grows to and flips it there. The UI computes no geometry.
- **Command:** `rib`, enabled in the model with a solid, opens the page.
- **i18n keys** (English and German): `token.Rib`, `tip.rib`, `rib.section`, `rib.curves`, `rib.curvesHint`, `rib.bodies`, `rib.bodiesHint`, `rib.thickness`, `rib.secondThickness`, `rib.side`, `rib.side.symmetric`, `rib.side.front`, `rib.side.back`, `rib.side.twoSides`, `rib.flip`; errors `error.Parameter.RibOpen` (`{objects}`: the curves), `error.Parameter.RibWithin` (`{objects}`); warning `warning.Rib.PartlyOpen` (`{objects}`), the code `Rib.PartlyOpen` of `FeatureWarning::RibPartlyOpen` as the warnings of the kernel are coded (`Sweep.SelfIntersecting`).

## Translation of old files

The old feature: `rib` with `sketch`, `thickness` (default 0) and `flip` (default false). The old regeneration (`feat_rib`) failed without a solid (`NothingToCut`), for a thickness not above 0 (`InvalidValue`) and for a sketch without open chains (`RibNeedsOpenSketch`); it took every open chain of the sketch (closed chains were left out), built per chain a band of a length `through_depth` on the material side of the chain extended straight at both ends, thickened it by ±t/2 about the plane, subtracted the solid, kept the piece that contains a probe next to the middle of the first segment, and failed with `RibNoContact` where that piece reached the far side or the ends of the band; on `RibNoContact` it tried the other side of the chain; then it added all pieces to the solid.

| Old | New |
|---|---|
| `rib` | Rib |
| `sketch` | references to the curves of the open chains of the sketch that are not construction geometry (`curves` in the translator, without the curves of closed chains) |
| `thickness` | `ThinWall::Symmetric(thickness)`; 0 or missing: the old regeneration failed (`after`), the feature is suppressed or left out as every failed old feature |
| `flip` and the side the old regeneration took | `flip` per chain, from the `located` block (below) |
| the solid | the scope: every solid of the kernel |

**Sides.** The old material side was left of the old direction of a chain (the order of its entities in the file), or right with `flip`, and the other one where that side found nothing. Which side was built is known only to the old regeneration. **The translator needs from the `located` block**, per rib and per open chain: a point of the chain and a point inside the piece the old regeneration kept (`located.ribs: [{ at: [x, y, z], inside: [x, y, z] }]`, the probe of the side it built), written by the earlier code base when it locates a file; the plan names it among the data of the locator ([fwpart-compatibility.md](fwpart-compatibility.md)). The translator finds the new chain through the first point and sets `flip` so that the material side contains the second (the side of the point against the chain at its foot: the signed distance, the front normal · (point − foot), classified against `LINEAR_RESOLUTION`; `Within` cannot occur for a point inside a rib of thickness above the resolution and fails the translation as a query error, as a point that no chain comes within the reach of, or that two come equally near). Where the chains of one old rib need different `flip`, it becomes two Ribs, one per side, the second after the first. A failed old rib (`after`) is suppressed. Without the block `tut-bracket` cannot be translated: its line runs from (8, 40) to (50, 8), the old default side (left) is open, and the old regeneration built the other one.

**Behaviour that differs from the old one:**
- **No change of side.** The old rib took the other side where the chosen one found nothing; the new one fails with `RibOpen`: a rib that changes sides on its own when an edit opens the side it had is a second rule behind the first. The translation takes the side the old one built, so old files do not see the difference.
- **Every enclosed piece along the chain.** The old rib kept the one piece that contains its probe (next to the middle of the first segment) and failed where that piece was open; the new one keeps every piece that borders the chain and is closed off. Where the old rib built, the new one holds its piece: the probe lay beside the chain in a piece that reached neither the far side nor the ends of the band. They differ where the bodies cut the slab along the chain into several enclosed pieces: the old one dropped the others. The part tests show whether an old file has such a rib (its volume grows); every rib of the corpus is one line across one space.
- **Curves.** The old band was an offset of the chain by its length; where that offset failed (a spline, an arc whose offset vanishes) it swept the band across the chord. The new growth area is bounded by the chain itself and needs no offset.
- **Closed chains.** The old rib left them out, and the translation leaves them out as it did; a new feature takes them, because they follow from the principle without a rule of their own.

## Tests

### Unit tests

`SketchContour::beside` (pm-sketch):
- A line through the reach: the two sides are the two parts of the disc, their areas add up to that of the disc (front plus back against the whole).
- A line ending inside the reach: the extensions reach its boundary; the names of the extensions are those of the end points.
- A polyline, an arc, a spline: the area against the area in closed form or by quadrature of the part of the reach on the side.
- A closed circle: back the disc inside it, front the reach with that disc as a hole.
- A hook whose extension crosses the chain, and an arc of three quarters of a turn whose extensions cross: the areas on the side of each piece of the chain, none twice; no failure.
- The same chain with two reaches of different size: the same areas within the smaller one (the result does not depend on the reach as long as it contains the chain).
- A diagonal through the centre of the box of a square: no piece of the boundary below the minimum size (the case a rectangle as the reach would fail).

`RibFeature` (pm-features):
- An L-bracket with a diagonal line in its middle plane, ending on the legs, short of them and inside them: in each case the volume of the triangle times the thickness, the faces `Side(E)`, `Start(entities)`, `End(entities)`; short of them also the face along the line and its extension, one face with both names.
- The end of the line exactly on a face, on an edge and at a vertex of the body: the same rib as for the end a little inside the body.
- A line through the wall of a shelled box, ending outside: the rib inside, the warning `RibPartlyOpen`; the volume equals that of the line ending in the wall (the result does not jump with the end of the line).
- The same with `flip` where the other side is open: `RibOpen`; with `flip` where both sides are closed (a line across a box): the other rib.
- A line inside the body: `RibWithin`. A line across an opening of the body: `RibOpen`.
- A line across two chambers: a rib in each. One chamber open: the rib in the other, the warning.
- A line short of a partition with a wall behind it: the rib up to the partition only.
- A cup with a circle in its floor plane, front: a ring rib out to its wall; back, with nothing inside the circle: `NoContact`.
- Two crossing lines in a box: two ribs that cross, one union.
- A rib between two bodies of the scope: both united with it.
- `Front(t)`, `Back(t)`, `TwoSides`: the slab on the side the wall says; `reflect` exchanges front and back.
- Thickness 0 and negative: `LengthNotPositive`; empty scope: `EmptyScope`; a curve of a Surface Sketch: `WrongKind`; a curve of a 3D Sketch: `ProfileInSpace`.
- A line along a face of the body: towards the space it borders, that space; into the body, `RibWithin`.
- A hook whose extensions run back along its own end segments, drawn in both orders: the same rib, including the area that touches the chain only where an extension runs along it.
- Regeneration after moving the line keeps the names of the faces of the rib.
- File round trip.

### Part tests (small old parts)

Written as old files and translated (`pm-testing translate-fwpart`), in `kernel/parts/rib/`, each value checked by hand in its expectations:

| Part test | Rib | Volume (mm³) |
|---|---|---|
| `a-gusset-in-the-corner-of-an-l-bracket` | the gusset (8, 40) → (50, 8), 6 mm, of an L-bracket 40 deep | 36672 |
| `a-line-through-the-walls-of-a-frame-fills-only-the-inside` | a line through both walls of a frame, 2 mm: the pieces outside left out | 16816 |
| `two-lines-across-a-frame-grow-down-and-up` | two chains of one old rib on different sides: two Ribs, 2 mm | 17712 |

### Part tests (old files)

| Part | Rib | Expected volume (mm³) |
|---|---|---|
| `tut-bracket` | line (8, 40) → (50, 8), 6 mm, both ends on faces of the bracket, the old regeneration changed the side | 36269.87614 |
| `tut-cupRibs` | line, 1.5 mm, both ends inside the wall of the cup | 10045.54062 |
| `tut-shelledRib` | line, 2 mm, both ends on the inner faces of the walls | 15535.638719 |
| `rib-across-dome-key-opening` | two ribs of one line each, 1.2 mm | 168536.283 (the fixture's `expected.json`) and the snapshot of the old part |
| `shell-lofted-handle-widened-133134` | two ribs of one line each, 1.2 and 1.5 mm | the snapshot of the old part |
| `hair-dryer-shell-left`, `hair-dryer-shell-right` | two ribs of one line each, 1.2 and 1.5 mm, no `flip` | the snapshot of the old part |

The tutorial volumes are those of `tests/tutorial-parts/expected.json` of the earlier code base, within 1 %.

## Open points

None. Decided at the sign-off:

- **A piece that borders the chain and is open is left out, with a warning** (principle 1, step 8): the result does not jump when the end of a line passes through a wall, Goal 2 holds for a line that ends beyond the body, and every rib the earlier code base built is built. The stricter rule, failing the whole rib (`RibOpen`) as an adding Extrude up to the next body does (`Unreached::Fails`), would fail a line drawn through a wall and an old file with such a line.
- **The profile is the chosen curves,** as every other profile of the kernel is given; a curve added to the sketch later is not part of the rib until the user picks it. The command of the UI takes every curve of a selected sketch, which covers the usual case, and the translation picks the curves of the old sketch (the earlier code base took the sketch as a whole).

## Links

Added with the build:

- `README.md`: an entry Rib in the list of features, with a link to this document.
- [thin-features.md](thin-features.md) links here; this document links to it.
- [extrude-start-draft.md](extrude-start-draft.md): from the end up to the next body to this document (the cut of a tool at bodies serves both; a rib normal to its sketch would be a thin Extrude up to the next body).
- [variables.md](variables.md): the thickness and the second thickness of the Rib in the table of the numbers of features.

## Corrections made while building

The text above is the design as built. Against the signed-off text it differs in these points; none changes the principle or a case of the table but the curves of a Surface Sketch and of a 3D Sketch, whose row now follows from the section "References":

- **A curve of a Surface Sketch fails as a reference, one of a 3D Sketch with `ProfileInSpace`.** The design said `PlanarOnly` for both, against its own section "References": the curves are resolved as the curves of a surface profile, which refuses the curves of a Surface Sketch with `WrongKind` and fails those of a 3D Sketch with `ProfileInSpace` before any chain is formed, as for the thin features ([thin-features.md](thin-features.md)). `SketchContour::beside` keeps `PlanarOnly` for a caller that hands it such a sketch.
- **`beside` takes the sketch.** The arrangement of the regions is a method of the sketch, and the name `Boundary(sources)` of the circle is created by it; the contour knows neither. `SketchContour::reach_boundary(sketch)` gives that name, so that the Rib reads the open pieces from the same name the areas carry. The reach is passed by reference.
- **The thickness is checked by `ThinWall::check`,** which the thin features already had; no function `positive` was moved.
- **The subtraction is `outside_solids`,** shared with the end of Extrude up to the next body, with the name of the copies optional: the Extrude names every face of its copies after the end they make, the Rib keeps the names of the faces of the bodies on the copies (it reads only the names of its own slab). `named_copy` and `moved_along` moved with it and with `prism` to the tool module.
- **The box of the bodies in the coordinates of the sketch** is `bodies_box` with the transform `into` them, not a second function: Extrude passes the identity.
- **`resolve_profile` takes the kinds** of the references instead of a `ProfileResult`, since the Rib builds no result of a profile; the sweeps pass `ProfileResult::profile_kinds`.
- **`Name::parts`** gives the names a face carries, the names of the faces merged into it or the name itself, so that a piece of a slab is classified by its faces whether or not the boolean merged any.
- **`SketchContour::normals_towards` gives a `ContourFoot`** (distance, foot and normal) instead of the distance and the normal: the translator measures the side of the located point from the foot, which the distance alone does not give.
- **The translator classifies a signed distance,** the front normal · (point − foot), against `LINEAR_RESOLUTION`, instead of `side_within`: the vector to the point is a length, not a direction, and its component along a unit normal is a distance.
- **The UI:** the group is `shapes`, where Hole is (the design said `modify` "as Hole"); a check field has no tip, so there is no `rib.flipTip`; the bodies are picked as the solids of their faces (`pickedSolid`), as for Hole. After the user finishes a sketch of only open curves nothing is selected, so the command takes the curves only when the sketch or its curves are selected.

Premises the build settled:

1. **The boolean handles the slab on faces, edges and vertices of a body.** A line that ends exactly on a face, on an edge (the corners of a frame, an extrusion symmetric about the plane of the sketch) or at a vertex (an extrusion to one side, the slab to one side) gives the same rib as a line that ends a little inside the body (`RibFeature` tests).
2. **Which pieces count.** A line through the wall of a shelled box builds the rib inside with the warning, of the volume of a line that ends in the wall; a line that ends on the inner faces or in the walls gives no warning. Two closed chambers give two ribs; one of them open, the other with the warning. A line short of a partition builds its rib up to the partition only. A line along a face of the body fills the space it borders, or fails `RibWithin` into the body.

Not built with this row: the part tests on the 7 files of the corpus, which need `located.ribs` from the locator of the earlier code base ([fwpart-compatibility.md](fwpart-compatibility.md), point 1) and run once it exists (the translation is tested on small old parts written in the tests and in the part tests above); a draft of a rib and a rib normal to its sketch (section 1, "Not built"). A face of the slab swept from a stretch the chain shares with an extension carries both names, merged (`Merged(Side(E), Side(P))`), and the Rib asks for an entity of its chain among the parts of a `Side` face, so the rule of principle 1, step 7 holds by itself, whichever name sorts first ([thin-features.md](thin-features.md), "A piece of the arrangement that lies on several curves"). Tests cover the case: a hook whose extensions run back along its own end segments, drawn in both orders, gives the same rib, and the area below its line, which touches the chain only along the shared stretches, is part of it; the same with its end segments split, whose pieces' names sort after those of the end points that name the extensions.
