# Pipe Cut

**Status: built** in kernel, file, session, protocol, UI and translation; the envelope past a fold (open point 1) and the part tests in `pm-testing` are not built (see [State of the implementation](#state-of-the-implementation)). This document specifies the feature Pipe Cut (in the earlier code base `pipeCut`, in its UI "Pipe Cutter"): a ball of radius r rolled along Edges of a Body removes every part of its Faces it reaches, and what remains is a sheet. It gives the goal, the principle, the tables of cases, the feature, the algorithm, the contracts, the costs, the UI, the translation of old files, the tests and what is open. What it shares with Lip/Groove, and why neither is a Boolean with a swept tool, is in [edge-sweeps.md](edge-sweeps.md). How the code is documented is in [writing-docs.md](writing-docs.md).

## Goal

A set E of Edges (the Edges chosen and every Edge of the Faces chosen), the Bodies they lie on (solids or sheets) and a radius r > 0. The result is what remains of the Faces of those Bodies when everything within r of E is removed: per Body one sheet per connected piece, under the name of the Body. In the old part files the pipe cut prepares a fill: it cuts a strip along a rim or a seam, and a meowNURBS fill, a knit or a thicken follows (`pipe-cut-crossing-cylinders`, `fill-chain-with-sliver-gaps-070406` and `-070612`, `fillet-fill-pocket-rim-203454`, `fill-over-draft-band`, `thicken-ring-walls-of-a-pipe-cut-210533`, `delete-fill-thicken-wall-204945`, `fillet-thickened-fill-walls-210032`, `fill-bumpy-strip-230416` among the fixtures of the earlier code base).

The earlier code base built some radii past the bend by chance and refused others (`hard-bugs/pipe-cut-folding-tube` of the earlier code base: 2, 3, 6, 6.5, 8 to 14 built, 3.5 to 5.5, 7, 7.5 refused, and the built ones changed under a rigid motion of the part).

## Principle

**The pipe cut keeps exactly the points of the Faces whose distance from E is at least r.** The zone Z = {p : d(p, E) < r}, the union of the open balls of radius r about the points of E, is removed; the result is the closure of what lies outside it, so a point at exactly r stays. The distance is the distance in space from the point set of the Edges (each Edge over its range, its Vertices included), not a distance along the Faces.

Every case below follows from this rule; nothing else decides what remains. The rest of the section says how the boundary of Z is built, because that is where the Faces are cut.

### The cells of the boundary of the zone

Every point p on the boundary of Z (d(p, E) = r) has a nearest point on E, its foot. By the foot the boundary falls into cells:

| Foot | Cell | Its Surface | Its boundary |
|---|---|---|---|
| an interior point of an Edge e | tube cell of e: the points C(s) + r·u, u a unit vector perpendicular to the tangent at C(s), s in the range of e | the circle of radius r in the normal plane at the start of e, swept along e: a Cylinder about a Line, a Torus about a Circle, a sweep Surface about any other Curve (`GeometricAlgorithmsCurve::sweep_along`) | the normal circles at the two ends of e; none for a ring Edge |
| a Vertex v of E | sphere cell of v: the points v + r·u for the directions u in which v is nearer than every Edge of E at v, u · t_i ≤ 0 for the unit tangent t_i of each Edge of E leaving v (a closed Edge from v to v leaves it twice) | the Sphere of radius r about v | arcs of the normal circles of the Edges at v, the great circles u · t_i = 0 |

A sphere cell is a spherical polygon cut by half-spaces through the centre:

| Edges of E at v | Directions u · t_i ≤ 0 | Sphere cell |
|---|---|---|
| one (the end of a chain) | a half-space | a hemisphere, bounded by the normal circle at the end |
| two at an angle (a corner of a chain) | a wedge of two half-spaces | a lune, bounded by one half of each normal circle; its two poles lie at v ± r·(t₁ × t₂)/\|t₁ × t₂\| |
| two tangent by the joint rule (`FaceAlgorithmsVertexRef::joint`), t₁ = −t₂ | a plane | none: the two tube cells meet along their common normal circle |
| three or more | a cone of half-spaces | the spherical polygon of the cone, or none where the tangents leave no direction behind all of them |
| three or more, two of them tangent | a plane cut by further half-spaces | none: the two tangent tubes share their normal circle, the other Edges have their own |
| two that leave in the same direction (t₁ = t₂), or one tangent to two others | | refused with `PipeCutError::Cusp`: one normal circle would bound three cells, which no sheet holds |
| none (a ring Edge, which has no Vertex) | | none |

The cells overlap wherever the zone about one part of E reaches into the zone about another: on the inner side of a corner, between two Edges closer than 2r, between the Edges of a chosen Face that is narrower than 2r. A part of a cell inside another cell is no boundary of Z. The construction does not trim the cells against each other: it cuts the Faces along every cell, and the distance decides afterwards which piece remains (see [Algorithm](#algorithm)). This is why the cells may overlap without a rule of their own, and why an Edge that comes near itself or another Edge needs none either.

The sphere cells are polygons and not whole Spheres for the sake of the joints: the cut of a Face along a tube and its cut along the sphere cell at the end of that tube meet where the normal circle they share pierces the Face, a Vertex both cells have. Whole Spheres would touch the tubes along those circles, and the two cuts would touch on the Face without a common Vertex.

### Folds

The tube cell of an Edge is regular where r · κ < 1, κ the curvature of the Edge: the point C(s) + r·u moves with the speed 1 − r·κ·cos φ along the Edge (φ the angle of u from the principal normal), and where r reaches a centre of curvature the cell folds over itself. The rule still defines the result there: the boundary of Z is then the trimmed envelope of the balls, with creases where two parts of the Edge are equally near. The kernel has no construction for that envelope (see [Open points](#open-points)), and a folding cell cannot be intersected. So a fold is refused, with the largest radius at which the Edge does not fold: **an Edge whose tube folds at r is refused with `PipeCutError::Folds`**, as the earlier code base reported `pipeCutRadius` with that radius.

## Table of cases

### The chosen objects

| Case | Result |
|---|---|
| Edges chosen | each Edge is in E |
| Faces chosen | every Edge of every Loop of each Face is in E, also an Edge between two chosen Faces (as in the earlier code base; the page says so in its hint) |
| an Edge chosen and also an Edge of a chosen Face | in E once |
| E empty (nothing chosen) | `ParameterError::NoEdges` |
| the Edges of E lie on several Bodies | every Body with an Edge of E is cut by the zone of all of E; a Body without one is not touched, however near it lies |
| r ≤ 0 or not a number | `ParameterError::LengthNotPositive` |
| a Body is a solid | its result is sheets |
| a Body is a sheet | its result is sheets; a boundary Edge of the sheet may be in E (`fill-chain-with-sliver-gaps`) |

The earlier code base asked for one Body (`pipeCutOneBody`), where its one solid held every lump of the part. This kernel keeps lumps as Bodies of their own, so the rule is stated for the Bodies of E; on one Body it is the old one.

### The cells of the zone

| Case | Cell | Notes |
|---|---|---|
| a straight Edge | tube cell on a Cylinder | exact, a special case of the sweep Surface, tested against it |
| a circular Edge with r < R | tube cell on a ring Torus | exact, the same |
| a circular Edge with r ≥ R | refused: `Folds` with R | r = R is a horn Torus that touches its axis; r > R a spindle Torus, whose inner part (the lemon) lies inside Z |
| any other Edge in a plane, r · κ < 1 over its range | tube cell on the sweep Surface of the circle | the fold is excluded by `SweepMotion::plane_crossing`, three-valued over the whole Edge |
| an Edge in no plane, r · κ < 1 over its range | tube cells on sweep Surfaces, one per piece of the Edge whose tangents lie in a cone narrower than a right angle; consecutive pieces share their normal circle as two tubes at a tangent joint do | the frame that carries a circle along a curve in no plane takes one reference direction over such a piece (`SweepMotion::minimizing`), and a short tube cell keeps the enclosures of the cut tight; the pieces come from halving the range, also of a closed Edge, whose frame does not close after a turn |
| any other Edge, r · κ ≥ 1 somewhere, or not proven below 1 | refused: `Folds` with the smallest radius of curvature of the Edge | |
| an Edge on a Curve on a Surface without its higher derivatives in closed form (no helix, circle or generator of a Cylinder or a Cone) | carried by its spine, the fit in space with its points and tangents held at both ends, within `FIT_TRUE_ACCURACY`; refused with `UnsupportedEdge` only where the fit does not reach the accuracy | the rule of the sweep for such a spine (`GeometricAlgorithmsCurve::spine`), see [Open points](#open-points) |
| an Edge on a rational NURBS curve | carried: its higher derivatives are exact | see [Open points](#open-points) |
| a Vertex of E with one, two or more Edges of E | sphere cell by the table above | |
| a Vertex where two Edges of E join tangentially | no sphere cell; the tubes share their normal circle | the joint rule of the Vertex, within its tolerance, so that no sliver of a lune arises |
| a ring Edge in a plane | a closed tube cell without a boundary | |

### The Faces

Each Face within reach of Z is cut along every cell it meets; each piece is then judged by the distance d of its inner point from E against r, with `compare_with_tolerance`:

| d against r | The piece | Example |
|---|---|---|
| `Less` | removed | the strip of a Face along a chosen Edge |
| `Greater` | kept | the rest of that Face |
| `Within` | kept: the piece lies on the boundary of Z at its inner point, and the rule keeps d = r | a Face that lies on a tube cell (a round of radius r about a chosen Edge of a sheet) |

One inner point decides a piece: every point of a Face at the distance r lies on a cell, and the Face is cut along every cell, so d − r keeps its sign within a piece.

| Configuration | What the rule gives |
|---|---|
| a Face beside a chosen Edge | the tube cell stands perpendicular on it along the line at distance r: cut transversally |
| a Face perpendicular to a chosen Edge at its end (the end Face of a cube Edge) | the normal circle at the end lies in the Face: an Edge of the zone lying in a Face, which the arrangement imprints as a section; the quarter disc inside it is removed |
| a corner of two chosen Edges on a cube | the poles of the lune lie on the third Edge of the corner: a Vertex of the zone on an Edge of the Body, one group of the arrangement |
| a Face narrower than 2r between chosen Edges (the top of a cube of 10 with r = 6) | every piece lies in Z: the Face is removed |
| a Face exactly 2r wide (r = 5 on that cube) | the tubes of opposite Edges touch along the middle line of the Face; the pieces on both sides lie in Z, the line itself is no area: the Face is removed |
| a Face whose far Edge lies at exactly r (r = 10 on a cube Edge of 10) | the cut runs along the far Edge within the tolerance; the piece inside is removed, nothing of the Face remains |
| a Face the zone touches from outside along a curve or in a point | not cut through: a curve of contact the arrangement imprints separates two kept pieces of one Face, which are joined again (see the next table) |
| a Face out of reach of Z (its box does not meet the boxes of the cells) | not touched, not copied |

### Edges after the cut

| Edge | Result |
|---|---|
| imprinted, between a removed and a kept piece | a boundary Edge of the result, on the boundary of Z |
| imprinted, between two removed pieces | removed with them |
| imprinted, between two kept pieces of one Face | removed, and the two pieces are one Face again (`merge_faces_along`): a Face the zone only touches stays one Face |
| an Edge of a Body between two kept Faces | stays |
| an Edge of a Body between a kept and a removed Face | a boundary Edge of the result |
| an Edge of E | removed with its Faces: every point of it lies at distance 0 |

### The result

| Case | Result |
|---|---|
| something remains of a Body | one sheet per connected piece; a single sheet keeps the name of the Body, several are pieces of it, each with a link `Piece` of the namer (also the one that keeps the ID of the Body), as after Delete Face |
| nothing remains of a Body, something of another | that Body is gone, as after a Delete Face of all its Faces |
| nothing remains of any Body | `ParameterError::NothingLeft` (a cube of 10 with r = 20 on its top Face) |
| a piece remains thinner than the minimum size | the check of the feature refuses it, as for every feature |

## Feature definition

`PipeCutFeature` in `pm-features` (module `pipe_cut`), a variant `Feature::PipeCut`, with the header of every feature and:

| Parameter | Type | Range, unit | Meaning |
|---|---|---|---|
| `edges` | `Vec<Reference>` to Edges | any number | Edges whose zone is removed |
| `faces` | `Vec<Reference>` to Faces | any number | Faces every Edge of which is in E |
| `radius` | `f64` | > 0, mm | the radius of the ball |

The radius is a plain number, as in every feature of the kernel today. `FeatureParameter` of `pm-features` names the numbers of a feature that an application drags and, by [variables.md](variables.md), that an expression drives; `radius` gets its variant there when that design extends it to every number of every feature. Until then the translator refuses an old pipe cut whose radius is an expression, as it refuses every expression.

- **References:** `edges` and `faces` resolve in the state before the feature.
- **Naming:** a new feature token `PipeCut`, appended at the end of `Token` (value 111; values never change). No Face is created: every kept piece of a Face carries the name of its Face, pieces are distinguished by the namer (`Piece` links). The new boundary Edges are named by the cell they lie on (open point 3). A Body keeps its name; the sheets of its pieces are pieces of it.
- **Regeneration:** resolve, check the parameters, one operation `OperationKind::PipeCut`, the namer at the end. The results replace the Bodies in the state.
- **Suppression and rollback:** as every feature; suppressed, the Bodies stay as they are, and a later reference to a rim of the cut fails as a reference.
- **File format:** `FeatureFile::PipeCut { name, suppressed, drivers, edges, faces, radius }` in `pm-api`, the variants by their names as every feature; `drivers` is empty while the radius has no `FeatureParameter`, and not written then.

## Algorithm

### Feature

1. Resolve `edges` and `faces`; E is the union of the Edges and of the Edges of the Loops of the Faces, sorted by ID, each once. Empty: `NoEdges`. Check r: `LengthNotPositive`.
2. `operation(OperationKind::PipeCut, |world| world.pipe_cut(&edges, radius, name))`.
3. No sheet for any Body: `NothingLeft`. Otherwise every Body of E is replaced by its sheets, named by the namer: one sheet under the name of the Body, several as its pieces.

### Operation

`OperationsWorld::pipe_cut(edges, radius, name) -> Result<Vec<(BodyId, Vec<BodyId>)>, PipeCutError>` in `pm-operations`, module `pipe_cut`: per Body of the Edges its sheets. It lives there because it needs the arrangement, which is private to the crate.

1. **Folds.** For each Edge of E, the circle of radius r in the normal plane at the start of the Edge (of each of its pieces, for an Edge in no plane), carried along it by the motion the sweep uses for that Curve (`SweepMotion::new` with the normal of its plane for a planar Curve, `SweepMotion::minimizing` otherwise), is tested with `SweepMotion::plane_crossing`: `Forward` passes; `Backward`, `Along` and `Folds` give `PipeCutError::Folds(edge, radius)` with the smallest radius of curvature of the Edge (below). A Curve the motion cannot carry gives `UnsupportedEdge(edge)`.
2. **The zone sheet.** One sheet, made of the cells of the [table](#the-cells-of-the-zone): per Edge (or piece of it) the tube cell from `GeometricAlgorithmsCurve::sweep_along` over its range; per Vertex with a cell a Face on the Sphere about it, bounded by the arcs of the normal circles of its Edges. The corners of a cell are the points ±(tᵢ × tⱼ) that lie behind every Edge, its side on a circle the arc between two consecutive corners whose middle lies behind every Edge. A circle with a side is split at its two corners into the side and the rest; a circle without one stays a whole ring Edge. The pole of the Sphere lies at the mean of the directions of the middles of the sides, inside the cell, which lies within the hemisphere about it, so that the loop of the cell runs once about the pole; the curves of the sides on the Sphere are fitted to the circles (`Curve::pcurve_on`). The next piece of a tube in pieces starts with the circle its predecessor carried to its end, so that the two share it exactly; a closed tube (a ring Edge, or a closed Edge joined tangentially to itself) is one Face without loops where its Surface closes over the range, otherwise its pieces in a ring. Cells that meet share the arcs where they meet: two tubes at a tangent joint their whole normal circle, a tube and the sphere cell of its end Vertex the arc of its end circle that bounds the cell. The rest of each normal circle is a free boundary of the sheet; it lies inside the zone of the neighbouring Edge, so no kept piece is ever bounded by it. The cells cross each other; the sheet is not trimmed.
3. **The arrangement, per Body.** Two participants: the Faces of the Body with `Imprint::Faces`, embedded; the zone sheet (a copy of it per Body, because stamping splits its Edges) with `Imprint::EdgesOnly`, not embedded. Not embedded, because the cuts of two cells on one Face have to be split where they cross, a point where the Face and two Faces of the one participant meet, which the arrangement finds only for a participant whose own pairs it asks (as for the sheet of a blend). It then asks the pairs of cells as well, whose curves nothing uses; cells that touch along a circle share it as an Edge, so that the touch is known and not searched. An Edge of the zone that lies in a Face of the Body (the normal circle at the end of a tube in the end Face of a block) is imprinted into the Face as a section; where two of them cross inside the Face, the Face gets a Vertex there, as the stamping gives a participant a vertex wherever an edge stamped into it ends. Phases 1 to 5 as for the boolean: candidates, events, cut curves, groups, imprinting. Bodies are not arranged against each other: a Body is cut by the zone, not by another Body.
4. **The selection.** For each piece of a Face of the Bodies, the distance of its inner point x (`FaceAlgorithmsFaceRef::inner_point`) from E: the smallest over the Edges of E whose boxes, grown by r, contain x, of the distance to the nearest point of the Edge over its range (`GeometricAlgorithmsCurve::project`, which ends at the Vertices). Compared with r as in the [table](#the-faces).
5. **The result.** The zone sheets are removed. The pieces judged removed go with `delete_faces`, which turns a solid into sheets, one per connected piece. The imprinted Edges between two kept pieces of one Face are given to `merge_faces_along`. Each new boundary Edge is named by `name` from its Face and the source of the cell its cut curve came from. The new boundary Edges are the imprinted Edges whose two sides lie in pieces of one Face of the Body, one kept and one removed; the source is that of the cell the imprint lies on, and where it lies along an Edge of the zone (a circle where two cells meet) that of the first of the cells of that Edge, a tube before a sphere cell, then by the order of the IDs of the Edges and Vertices of E.

The world is changed only through the arrangement and the removal; on an error the operation returns before it removes anything, and the feature discards its world as every feature does.

### Coincident tube supports

Several successive circular Edges can follow one circle. Their tube Faces then share one torus. An intersection Curve of the workpiece with one tube may lie on the Surface of the next tube over its entire length. For each such section the arrangement checks the trim of the other Face with `FaceAlgorithmsFaceRef::meets_except_ends`. The two flags mark section ends already recorded as events of the cut, within the sum of the event and intersection tolerances.

| Section against the other Face | Action |
|---|---|
| Extended Face, or middle inside or on the boundary | Report coincidence |
| Middle outside and a crossing in the interior, a run along a Lane or a hit at an unmarked end | Report coincidence |
| Middle outside and no rim hits except isolated points at marked ends | Keep the existing events |

An end exemption applies only to hits within the section tolerance of the corresponding end. Each section needs a classification and, for an outside middle, one search for crossings of its Curve with the rim. Ordinary point intersections keep their existing treatment.

### Tolerances

| Comparison | Function | Tolerance |
|---|---|---|
| the tube about an Edge folds | `SweepMotion::plane_crossing` | the tolerance of the Edge, at least the linear resolution; anything but `Forward` is a fold |
| two Edges of E tangent at a Vertex | `FaceAlgorithmsVertexRef::joint` | the tolerance of the Vertex (angle times lever) |
| the distance of an inner point from E against r | `compare_with_tolerance(d, r, tol)` | the tolerance of the nearest Edge of E, at least `LINEAR_RESOLUTION` (`floored_tolerance`): the point lies on its Surface exactly, the Edge within its tolerance of its Curve; `Within` keeps the piece |
| everything the arrangement compares | its own | its own |

### Reused functions

`GeometricAlgorithmsCurve::sweep_along` (the tube), `SweepMotion::new`, `SweepMotion::minimizing`, `SweepMotion::plane_crossing` (the fold), `CurveEval::tangent_cone` (the pieces of an Edge in no plane), `Curve::signed_curvature_range` (the radius reported with a fold), `FaceAlgorithmsVertexRef::joint` (tangent joints), the arrangement of `pm-operations` (`Participants`, `ParticipantSpec`, the table and the stamping, phases 1 to 5), `FaceAlgorithmsFaceRef::inner_point`, `GeometricAlgorithmsCurve::project` (the distance), `OperationsWorld::delete_faces`, `OperationsWorld::merge_faces_along`, the namer of `pm-features`.

### New functions

| Crate | Function | What it does |
|---|---|---|
| `pm-geometry` | `Curve::curvature_range`, the sibling of `Curve::signed_curvature_range` without a normal for a curve in no plane | the range of the curvature over a range of the parameter, an enclosure as the planar one is (closed forms for the analytic kinds, per piece for a NURBS curve). The datum of `Folds` is the inverse of its upper end: the reported radius is never above the true one, so every radius below it is free of folds. It decides nothing |
| `pm-geometry` | `NormalCone::is_narrower_than_right_angle` | whether the tangents of a range lie in a cone narrower than a right angle, the condition of the minimizing frame; the sweep, the sweep Surface and the pieces of a tube ask it alike |
| `pm-operations` | `OperationsWorld::pipe_cut` with `PipeCutError`, `PipeCutSource` and `PipeCutRim` (what the naming callback is given: the Face and the source) | the operation above |
| `pm-operations`, module `pipe_cut` (private) | the zone sheet: the cells, the cone of a sphere cell from the tangents, the pieces of an Edge in no plane | concepts of this module only |
| `pm-features` | `PipeCutFeature`, `OperationKind::PipeCut`, `OperationError::PipeCut(PipeCutError)`, `ParameterError::{NoEdges, NothingLeft}` | the feature |
| `pm-naming` | `Token::PipeCut` | the feature token |
| `pm-api` | `FeatureFile::PipeCut` | the file format |
| `pm-fwpart` | `Builder::pipe_cut` in the translator | see [Translation](#translation-of-old-files) |

`NoEdges` is shared with Lip/Groove ([lip.md](lip.md)), `NothingLeft` with Move Face ([move-face.md](move-face.md)).

## Contracts

**`OperationsWorld::pipe_cut`**

- *Preconditions:* `edges` is not empty, sorted, each once, every one an Edge of the world; `radius` is finite and > 0.
- *Postconditions:* every Face of the result is a piece of a Face of a Body of `edges` on its Surface with its facing; every point of it lies at a distance ≥ r − tol from E; every boundary Edge of the result that its Body did not have lies at the distance r from E within its tolerance; the Faces out of reach of the zone are unchanged (same IDs). A Body with an empty list has nothing left.
- *Errors (`PipeCutError`), each a code with data for the UI:*

| Variant | Data | When |
|---|---|---|
| `Folds` | the Edge, the smallest radius of curvature of the Edge in mm | the tube about the Edge folds or is not proven not to fold |
| `UnsupportedEdge` | the Edge | the Curve of the Edge is no spine a sweep can carry, needs more pieces than the halvings give, or a side of a sphere cell at its end cannot be fitted on the Sphere |
| `Cusp` | the Vertex | two Edges of E leave the Vertex in the same direction, or one joins two others tangentially |
| `IntersectionFailed` | the pair, the error of the intersection | as for knitting and the boolean, from `ArrangementError` |
| `ToleranceExceeded` | the position, the tolerance | as there |
| `BelowMinimumSize` | the two Vertices | as there |
| `SeamedRing` | the Edge | as there |
| `NoRing` | the Face | as there |

The world is unchanged by an error.

**`PipeCutFeature`**: the errors of the [table of the chosen objects](#the-chosen-objects), `NothingLeft`, `Operation(PipeCut(…))`, `Reference` for a reference that does not resolve, `Check` for a result below the minimum size.

## Costs

For n Edges in E, m Vertices of E, F Faces within reach of the zone and k cut curves:

| Step | Cost | Memory |
|---|---|---|
| folds | per Edge one `plane_crossing` over its range (interval arithmetic, refined where it is not decided) | none kept |
| zone sheet | per Edge one sweep Surface (an `Arc`, closed forms for Lines and Circles), per Vertex one Sphere and its arcs | O(n + m) Faces and Edges per Body, removed at the end |
| arrangement | the candidate pairs from box trees, O((F + n + m) log(F + n + m) + pairs); per pair an intersection, closed forms for a Plane, Cylinder or Sphere against a Cylinder, Torus or Sphere, marched otherwise; the self pairs of the zone are the cells of neighbouring Edges and Vertices, O(n + m), which are computed and not used | the cut curves and the pieces of the Faces |
| selection | per piece one query of the tree of the Edges of E and one projection per Edge whose grown box holds the point | none kept |
| removal | `delete_faces` and `merge_faces_along` over the pieces | |

The Bodies are changed in place: Faces out of reach keep their IDs and are shared with the state before the feature (the arena shares what does not change), so the history grows by the Faces cut, not by the Bodies. Inner loops allocate nothing beyond what the arrangement allocates.

## UI

A feature module `pipe-cut-feature.tsx` in `app/packages/ui/src/features`, in the registry, kind `pipeCut`:

| Element | Content |
|---|---|
| definition | icon `pipeCut` (new), label `token.PipeCut`, group `modify`, tabs `ON_BOTH_TABS` (it works on solids and sheets and makes sheets, as Delete Face), toolbar `pipeCut` |
| new feature | `edges` from the selected Edges, `faces` from the selected Faces, `radius` `DEFAULT_PIPE_RADIUS` = 2 mm (the default of the earlier code base: a strip that shows on a part of usual size) |
| page | Section `pipeCut.section`; selection box `pipeCut.edges` (kinds `edge`, a pick toggles one, hint `pipeCut.edgesHint`); selection box `pipeCut.faces` (kinds `face`, hint `pipeCut.facesHint`: every Edge of the Face is cut along); measure field `pipeCut.radius` (unit length, marked invalid on `Parameter.LengthNotPositive`) |
| complete, previewable | at least one Edge or Face |
| preview | the ghost preview of the result (`ghostPreview`), with the preview modes |
| command | `pipeCut`, tip `tip.pipeCut`, enabled in the model with a Body |

i18n keys, English and German: `token.PipeCut` ("Pipe Cut"), `tip.pipeCut`, `pipeCut.section`, `pipeCut.edges`, `pipeCut.edgesHint`, `pipeCut.faces`, `pipeCut.facesHint`, `pipeCut.radius`; the errors `error.Operation.PipeCut.Folds` ("{o0} bends too tightly for this radius: it must be smaller than {n0} mm."), `error.Operation.PipeCut.UnsupportedEdge`, `error.Operation.PipeCut.IntersectionFailed` and the other failures of the arrangement as for Knit, `error.Parameter.NoEdges`, `error.Parameter.NothingLeft`. The texts of the earlier code base (`pm.pipeCutPath` "Ball path", `pm.pipeCutHint`, `err.pipeCutRadius`, …) are a starting point, rewritten in the vocabulary of this UI. The protocol type of the parameters is generated from Rust as for every feature.

## Translation of old files

The translator (`kernel/crates/fwpart/src/lib.rs`, a branch `"pipeCut" => self.pipe_cut(f)` beside `deleteFace`):

| Old field | New | Default, difference |
|---|---|---|
| `id` | the name drawn with `new_feature_name(Token::PipeCut)`; `features[id]` records it | |
| `radius` | `radius` | absent: 0, which fails with `LengthNotPositive` as the old one failed with `invalidValue` |
| `edges` (`{faces, at}`) | `edges`, each by `Builder::edge` | |
| `faces` (names) | `faces`, each name by `Builder::faces` (a name may be several Faces of this kernel) | where one old Face is several Faces here, the Edges between them were no Edges of the old Face: the translator passes the Edges of the boundary of their union in `edges` instead of the Faces |
| the old Body (the solid with all its lumps, or the sheet under a key of `surfaces`) | the Bodies of the references | the old key is removed from `surfaces`, the sheets of the result are inserted under the `id` of the feature, also where the old Body was a solid (as the old feature stored its result under its `id`) |

What the translator needs from the located block: the interior points of every Face named in `faces` and in the `faces` of the Edge references (`face_points`), and the middle of every Edge (`at`). Nothing else.

**Old errors and new codes:**

| Old | New |
|---|---|
| `invalidValue` (radius ≤ 0) | `Parameter.LengthNotPositive` |
| `missingReference` (nothing chosen, a reference unresolved) | `Parameter.NoEdges`; a reference that does not resolve fails in the translator (`Query`) |
| `pipeCutOneBody` (references on the solid and on a sheet, or on two sheets) | none: every Body of the references is cut |
| `pipeCutRadius` with `max` (the largest fold-free radius, floored to 0.01) | `Operation.PipeCut.Folds` with the smallest radius of curvature (not floored; the UI rounds) |
| `pipeCutNothingLeft` | `Parameter.NothingLeft` |
| `pipeCutFailed` | the failure of the arrangement |

**Where the result differs from the old one:**

| Case | Old | New |
|---|---|---|
| a radius past the bend of an Edge (the saddle from 3.08 mm, a circle with r > R) | built for some radii, by chance and not under every motion; refused for others | refused with `Folds` for every such radius (open point 1); the old parts with such a cut stop there: `pipe-cut-saddle-folding-pipe` (r 8), and to be measured `thicken-ring-walls-of-a-pipe-cut-210533` (r 11 and r 7, one Edge each), `fillet-thickened-fill-walls-210032` (r 11, one Edge) and `delete-fill-thicken-wall-204945` (r 8, two Edges) |
| a closed Edge | split into two halves, two tubes joined at the split | in a plane one closed tube; in no plane tubes in pieces that share their normal circles; no cell at its Vertex, which is a tangent joint of the Edge with itself |
| the tangent joints of a chain | the tangent of the tube corrected and blended along the path | none needed: the tubes share their normal circle |
| everything else | the pieces whose samples lay mostly inside the tool dropped | the pieces whose inner point lies within r dropped: the same pieces where the old samples agreed |

Old parts whose pipe cut failed and is followed have it suppressed, by the general rule of the translator.

## Tests

### Unit tests (`pm-operations`, module `pipe_cut`; `pm-geometry`)

- The cells: a straight Edge gives a Cylinder, a circular one a ring Torus, an Ellipse and a NURBS Curve a sweep Surface; the Cylinder and the Torus against the sweep Surface of the same circle (the special cases against the general case: the same points within the linear resolution, the same areas of the cut Faces). An Edge in no plane that turns by more than a right angle (a helix-like NURBS curve, a closed saddle curve): pieces that share their normal circles, and every point of every piece at r from the Edge.
- Sphere cells: an end gives a hemisphere; a corner of 90° a lune whose poles lie on the line of t₁ × t₂; two tangent Edges no cell; a corner of a cube with its three Edges an octant; three tangents that leave no direction behind them no cell.
- Folds: a circle of R = 10 with r = 9.99 builds; r = 10 and r = 12 give `Folds` with 10; an Ellipse with semi-axes 10 and 5 gives `Folds` from r = 2.5 with 2.5; the range of the curvature of a Line, a Circle, an Ellipse over ranges with and without an end of the major axis, and of a NURBS Curve in a plane and in no plane, each holding the sampled curvatures.
- The selection: a piece at exactly r (a Face on a Cylinder of radius r about a chosen Edge) is kept; slightly inside, removed; slightly outside, kept.
- A Face the zone touches along a line stays one Face after the cut.
- Two Bodies with a chosen Edge each: both cut by the zone of both Edges; a third Body within r of an Edge and without a chosen Edge unchanged.

### Part tests (`pm-testing`), from the old tests of the earlier code base, with their values

| Part | Expected |
|---|---|
| cube of 10, one top Edge, r = 2 | the two Faces at the Edge 80 each, the two end Faces 100 − π each, the others 100; total 560 − 2π; one sheet |
| the same, r = 10 | the two Faces at the Edge removed, the end Faces 100 − 25π each; total 400 − 50π |
| cube of 10, its top Face, r = 2 | top 36, sides 80 each, bottom 100 |
| the same with r = 5, 6, 10 | top removed; total 100 + 4 · side with side 50, 40, 0 |
| cube of 10, a top Edge and a vertical Edge meeting it | the side Face at both 64, the bottom 100 − π |
| an L-shaped block, along the Edges of its reflex corner | the old values of the earlier code base |
| cylinder of radius 10 and height 10, its top rim, r = 2 | top 64π, side 160π |
| a stadium, its top rim (a tangent chain, no sphere cell) | top 120 + 9π, the arc side 40π |
| a stadium, one straight Edge (ball ends) | the old values: the side at the Edge 160, the next side 200, the top 200 + 25π − 40 − the lens |
| a block filleted with radius 3, the Faces of the round, r = 1 | the old values: top 60, each round Face (1.5π − 2b) · 8 with b = 3 · 2 · asin(1/6) |
| a planar sheet, one boundary Edge, r = 2 | 80 of 100 |
| cylinder of radius 10, its rim, r = 12 | `Folds` with 10 |
| cube of 10, its top Face, r = 20 | `NothingLeft` |
| radius 0 | `LengthNotPositive` |
| no reference | `NoEdges` |
| every part above mirrored, and moved by a rigid motion | the same areas: no result depends on the handedness or the position |

### Translated old parts

`pipe-cut-crossing-cylinders` (r 0.4 about the Edges of F5.B0), `pipe-cut-saddle-closed-edge` (r 2; a closed Edge in no plane), `pipe-cut-saddle-folding-pipe` (r 8: `Folds` with 3.08), `fill-chain-with-sliver-gaps-070406` and `-070612` (r 2 on four Edges and a Face; in `-070612` a second cut of r 0.5 on five Edges, among them boundary Edges of sheets), `fillet-fill-pocket-rim-203454` (r 2, 8 Edges), `fill-over-draft-band` (r 2, two Edges and a Face), `thicken-ring-walls-of-a-pipe-cut-210533` (r 11 and r 7), `delete-fill-thicken-wall-204945` (r 8), `fillet-thickened-fill-walls-210032` (r 11), `fill-bumpy-strip-230416` (two cuts of r 2 on two Edges each): translated and regenerated; the areas of the kept Faces against those the old code base reports for the same file.

## Open points

None. Decided at the sign-off:

1. **A fold is refused with `Folds` and the radius,** the old parts with such radii stop at the pipe cut. The rule defines the result past the bend of an Edge (the trimmed envelope of the balls); its construction (the envelope up to its cuspidal Edge, trimmed where it meets itself) is planned when a part needs it.
2. **The sweep is given the spines it does not take, before the pipe cut is built, by one rule for every user of the sweep.** A `SweepMotion` took a Line, a Circle, an Ellipse, a NURBS curve without weights and a helix on a Cylinder or a Cone, because the third and fourth derivatives of a sweep Surface need the fourth and fifth of its spine in closed form (`Curve::has_higher_derivatives`). Two kinds of Curve were not carried. A rational NURBS curve (the conic in which two analytic Surfaces meet, where it is no Circle and no Ellipse) gets its fourth and fifth derivative by the quotient rule, which is exact, and is then a spine like any other (built). A Curve on a Surface that is no helix (the image of an Edge on an offset Surface, as Hollow, Thicken and Offset Surface leave it; the contact Curve of a blend) cannot get them in closed form in general: they need the partial derivatives of its Surface up to the fifth order, which a procedural Surface (an offset, a blend, a sweep) does not have, and each order asked of one asks a higher order of what it is built from. The sweep takes such a Curve by its fit in space, as [curve-features.md](curve-features.md) (principle 6) says for a path: its spine (`GeometricAlgorithmsCurve::spine`, built) holds the point and the first derivative of the Curve at both ends (`Nurbs::fit_with_ends`), so that it starts, ends and meets its neighbours as the Curve does, and lies within `FIT_TRUE_ACCURACY` (1.6 · `FIT_ACCURACY`) of it between them. Every Face, Edge and Vertex of the sweep is built on the one spine, so they agree with each other exactly; they lie within that deviation, below the linear resolution and so within the least tolerance of an Edge or a Vertex, of where the Curve would put them. The tube is the set of points at the radius from the spine, as the frame keeps the circle in the normal plane of the spine and turns it only about the tangent, so it lies within `FIT_TRUE_ACCURACY` of the tube about the Edge; a profile that is no circle about the path also moves by its lever times the angle between the frames of the fit and of the Curve, a deviation of the shape alone ([sweep.md](sweep.md), principle 6). With this no Edge is refused for its kind of Curve; `UnsupportedEdge` stays for a Curve the fit does not reach. Draft takes its neutral curves by the same rule ([draft.md](draft.md#which-faces-are-drafted)). Rejected: a tube Surface of the pipe cut's own, a second sweep beside the one the kernel has.
3. **The new rim Edges are named `Boundary(Face, source)`,** the source being the Edge of E of a tube cell or the Vertex of E of a sphere cell. By the namer from their one Face alone, a Face cut along two Edges would get two rims that only their location tells apart, and a fill that follows would lose its reference when the part changes. The token `Boundary` exists as the derivation of a Surface Sketch; as the role of an Edge it gets a second meaning, as `SplitLine` is a feature and a role.

## State of the implementation

Built: the operation (`pm-operations`, module `pipe_cut` with the zone sheet in `pipe_cut::zone`), the feature, the file format, the session, the protocol, the UI module and the translation of `pipeCut` (`pm-fwpart`, module `pipe_cut`). Unit tests: in `pm-operations` the cells (three tubes, an octant and three hemispheres at a cube corner; one ring Torus without a sphere cell about a closed circle), a boundary Edge of a planar sheet, a top Edge of a cube, the rim of a cylinder, the corner of two Edges of a cube, a Face narrower than 2r removed, two Bodies cut by the zone of both and a third untouched, the fold of a circle; in `pm-geometry` the range of the curvature in a plane and in no plane; in `pm-features` the feature on a block and its errors; in `pm-fwpart` the translation along an Edge, of a Face, and its refusals.

**Decided while building, to be confirmed:**

- Two Edges of E that leave a Vertex in the same direction, or one that joins two others tangentially, are refused with `PipeCutError::Cusp`: a normal circle would bound three cells. The rule defines the result there; the one sheet of the zone cannot hold it.
- The sphere cell is a Face on a Sphere whose pole lies inside it, at the mean direction of the middles of its sides, with the curves of its sides fitted on the Sphere; its sides split their circles at the corners, as the [algorithm](#operation) says.
- The new boundary Edges are found as the imprinted Edges between a kept and a removed piece of one Face; an imprint along an Edge of the zone takes the source of its first cell, a tube before a sphere cell, then by ID.
- `NothingLeft` names the first Body of E.
