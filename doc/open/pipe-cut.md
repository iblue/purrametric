# Pipe Cut

**Status: draft, not signed off.** This document specifies the feature Pipe Cut (in the earlier code base `pipeCut`, in its UI "Pipe Cutter"): a ball of radius r rolled along Edges of a Body removes every part of its Faces it reaches, and what remains is a sheet. It gives the goal, the principle, the tables of cases, the feature, the algorithm, the contracts, the costs, the UI, the translation of old files, the tests and what is open. What it shares with Lip/Groove, and why neither is a Boolean with a swept tool, is in [edge-sweeps.md](edge-sweeps.md). How the code is documented is in [writing-docs.md](../writing-docs.md).

## Goal

A Body B (solid or sheet), a set E of Edges of B (the Edges chosen and every Edge of the Faces chosen) and a radius r > 0. The result is what remains of the Faces of B when everything within r of E is removed: one sheet per connected piece, under the name of B. In the old part files the pipe cut prepares a fill: it cuts a strip along a rim or a seam, and a meowNURBS fill, a knit or a thicken follows (`pipe-cut-crossing-cylinders`, `fill-chain-with-sliver-gaps`, `fillet-fill-pocket-rim`, `fill-over-draft-band`, `thicken-ring-walls`, `delete-fill-thicken-wall` and others among the fixtures of the earlier code base).

The earlier code base built some radii past the bend by chance and refused others (`hard-bugs/pipe-cut-folding-tube` of the earlier code base: 2, 3, 6, 6.5, 8 to 14 built, 3.5 to 5.5, 7, 7.5 refused, and the built ones changed under a rigid motion of the part).

## Principle

**The pipe cut keeps exactly the points of the Faces of B whose distance from E is at least r.** The zone Z = {p : d(p, E) < r}, the union of the open balls of radius r about the points of E, is removed; the result is the closure of what lies outside it, so a point at exactly r stays. The distance is the distance in space from the point set of the Edges (each Edge over its range, its Vertices included), not a distance along the Faces.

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
| none (a ring Edge, which has no Vertex) | | none |

The cells overlap wherever the zone about one part of E reaches into the zone about another: on the inner side of a corner, between two Edges closer than 2r, between the Edges of a chosen Face that is narrower than 2r. A part of a cell inside another cell is no boundary of Z. The construction does not trim the cells against each other: it cuts the Faces of B along every cell, and the distance decides afterwards which piece remains (see [Algorithm](#algorithm)). This is why the cells may overlap without a rule of their own.

### Folds

The tube cell of an Edge is regular where r · κ < 1, κ the curvature of the Edge: the point C(s) + r·u moves with the speed 1 − r·κ·cos φ along the Edge (φ the angle of u from the principal normal), and where r reaches a centre of curvature the cell folds over itself. The rule still defines the result there: the boundary of Z is then the trimmed envelope of the balls, with creases where two parts of the Edge are equally near. The kernel has no construction for that envelope (see [Open points](#open-points)), and a folding cell cannot be intersected. So a fold is refused, with the largest radius at which the Edge does not fold: **an Edge whose tube folds at r is refused with `PipeCutError::Folds`**, as the earlier code base reported `pipeCutRadius` with that radius.

## Table of cases

### The chosen objects

| Case | Result |
|---|---|
| Edges chosen | each Edge is in E |
| Faces chosen | every Edge of every Loop of each Face is in E, also an Edge between two chosen Faces |
| an Edge chosen and also an Edge of a chosen Face | in E once |
| E empty (nothing chosen) | `ParameterError::NoEdges` |
| the Edges of E lie on more than one Body | `ParameterError::EdgesOnSeveralBodies` with the Bodies |
| r ≤ 0 or not a number | `ParameterError::LengthNotPositive` |
| B is a solid | the result is sheets |
| B is a sheet | the result is sheets; a boundary Edge of the sheet may be in E (`fill-chain-with-sliver-gaps`) |

### The cells of the zone

| Case | Cell | Notes |
|---|---|---|
| a straight Edge | tube cell on a Cylinder | exact, a special case of the sweep Surface, tested against it |
| a circular Edge with r < R | tube cell on a ring Torus | exact, the same |
| a circular Edge with r ≥ R | refused: `Folds` with R | r = R is a horn Torus that touches its axis; r > R a spindle Torus, whose inner part (the lemon) lies inside Z |
| any other Edge, r · κ < 1 over its range | tube cell on the sweep Surface of the circle | the fold is excluded by `SweepMotion::plane_crossing`, three-valued over the whole Edge |
| any other Edge, r · κ ≥ 1 somewhere, or not proven below 1 | refused: `Folds` with the smallest radius of curvature of the Edge | |
| an Edge on a Curve the sweep takes as no spine (a Curve on a Surface that is no helix, e.g. the Curve of an intersection) | refused: `UnsupportedEdge` | a missing piece of the kernel, see [Open points](#open-points) |
| a Vertex of E with one, two or more Edges of E | sphere cell by the table above | |
| a Vertex where two Edges of E join tangentially | no sphere cell; the tubes share their normal circle | the joint rule of the Vertex, within its tolerance, so that no sliver of a lune arises |
| a ring Edge | a closed tube cell without a boundary | |

### The Faces of B

Each Face of B within reach of Z is cut along every cell it meets; each piece is then judged by the distance d of its inner point from E against r, with `compare_with_tolerance`:

| d against r | The piece | Example |
|---|---|---|
| `Less` | removed | the strip of a Face along a chosen Edge |
| `Greater` | kept | the rest of that Face |
| `Within` | kept: the piece lies on the boundary of Z at its inner point, and the rule keeps d = r | a Face that lies on a tube cell (a round of radius r about a chosen Edge) |

| Configuration | What the rule gives |
|---|---|
| a Face beside a chosen Edge | the tube cell stands perpendicular on it along the line at distance r: cut transversally |
| a Face perpendicular to a chosen Edge at its end (the end Face of a cube Edge) | the normal circle at the end lies in the Face: an Edge of the zone lying in a Face, which the arrangement imprints as a section; the quarter disc inside it is removed |
| a corner of two chosen Edges on a cube | the poles of the lune lie on the third Edge of the corner: a Vertex of the zone on an Edge of B, one group of the arrangement |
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
| an Edge of B between two kept Faces | stays |
| an Edge of B between a kept and a removed Face | a boundary Edge of the result |
| an Edge of E | removed with its Faces: every point of it lies at distance 0 |

### The result

| Case | Result |
|---|---|
| something remains | one sheet per connected piece; the first under the name of B, the others named as pieces of it by the namer, as after Delete Face |
| nothing remains | `ParameterError::NothingLeft` (a cube of 10 with r = 20 on its top Face) |
| a piece remains thinner than the minimum size | the check of the feature refuses it, as for every feature |

## Feature definition

`PipeCutFeature` in `pm-features` (module `pipe_cut`), a variant `Feature::PipeCut`, with the header of every feature and:

| Parameter | Type | Range, unit | Meaning |
|---|---|---|---|
| `edges` | `Vec<Reference>` to Edges | any number | Edges whose zone is removed |
| `faces` | `Vec<Reference>` to Faces | any number | Faces every Edge of which is in E |
| `radius` | `f64`, a `FeatureParameter` (expressions) | > 0, mm | the radius of the ball |

- **References:** `edges` and `faces` resolve in the state before the feature; all must lie on one Body.
- **Naming:** a new feature token `PipeCut`, appended at the end of `Token` (its value is the next free one when it is built; values never change). No Face is created: every kept piece of a Face carries the name of its Face, pieces are distinguished by the namer (`Piece` links). The new boundary Edges are named by the cell they lie on, `Boundary(Face, source)`, the source being the Edge of E of a tube cell or the Vertex of E of a sphere cell, so that a fill that follows references "the rim of Face F along Edge e" and keeps it when the part changes (open point 4). The Body keeps its name; the sheets of the pieces are pieces of it.
- **Regeneration:** resolve, check the parameters, one operation `OperationKind::PipeCut`, the namer at the end. The result replaces B in the state.
- **Suppression and rollback:** as every feature; suppressed, B stays as it is, and a later reference to a rim of the cut fails as a reference.
- **File format:** `FeatureFile::PipeCut { name, suppressed, edges, faces, radius }` in `pm-api`, the variants by their names as every feature.

## Algorithm

### Feature

1. Resolve `edges` and `faces`; E is the union of the Edges and of the Edges of the Loops of the Faces, sorted by ID, each once. Empty: `NoEdges`. Check r: `LengthNotPositive`. The Body of each Edge: more than one: `EdgesOnSeveralBodies`.
2. `operation(OperationKind::PipeCut, |world| world.pipe_cut(body, &edges, radius, name))`.
3. An empty result: `NothingLeft`. Otherwise B is replaced by the sheets, the first under the name of B.

### Operation

`OperationsWorld::pipe_cut(body, edges, radius, name) -> Result<Vec<BodyId>, PipeCutError>` in `pm-operations`, module `pipe_cut`. It lives there because it needs the arrangement, which is private to the crate.

1. **Folds.** For each Edge of E, the circle of radius r in the normal plane at the start of the Edge, carried along it by the motion the sweep uses for that Curve (`SweepMotion::new` with the normal of its plane for a planar Curve, `SweepMotion::minimizing` otherwise), is tested with `SweepMotion::plane_crossing`: `Forward` passes; `Backward`, `Along` and `Folds` give `PipeCutError::Folds(edge, radius)` with the smallest radius of curvature of the Edge (new, below). A Curve the motion cannot carry gives `UnsupportedEdge(edge)`.
2. **The zone sheet.** One sheet body, made of the cells of the [table](#the-cells-of-the-zone): per Edge the tube cell from `GeometricAlgorithmsCurve::sweep_along` over the range of the Edge; per Vertex with a cell a Face on the Sphere about it, bounded by the arcs of the normal circles of its Edges. Cells that meet share the arcs where they meet: two tubes at a tangent joint their whole normal circle, a tube and the sphere cell of its end Vertex the arc of its end circle that bounds the cell. The rest of each normal circle is a free boundary of the sheet; it lies inside the zone of the neighbouring Edge, so no kept piece is ever bounded by it. The cells cross each other; the sheet is not trimmed.
3. **The arrangement.** Two participants: the Faces of B with `Imprint::Faces`, embedded; the zone sheet with `Imprint::EdgesOnly`, not embedded, so that its own pairs are intersected (its cells cross each other, as the cells of the sheet of a blend do). Phases 1 to 5 as for the boolean: candidates, events, cut curves, groups, imprinting. The Faces of B are cut along every cell they meet, the curves split at every crossing of two cells.
4. **The selection.** For each piece of a Face of B, the distance of its inner point x from E: the smallest over the Edges of E whose boxes, grown by r, contain x, of the distance to the nearest point of the Edge over its range (`GeometricAlgorithmsCurve::project`, which ends at the Vertices). Compared with r as in the [table](#the-faces-of-b).
5. **The result.** The zone sheet is removed. The pieces judged removed go with `delete_faces`, which turns a solid into sheets, one per connected piece. The imprinted Edges between two kept pieces of one Face are given to `merge_faces_along`. Each new boundary Edge is named by `name` from its Face and the source of the cell its cut curve came from.

The world is changed only through the arrangement and the removal; on an error the operation returns before it removes anything, and the feature discards its world as every feature does.

### Tolerances

| Comparison | Function | Tolerance |
|---|---|---|
| the tube about an Edge folds | `SweepMotion::plane_crossing` | the tolerance of the sweep for the Edge (its own, as the sweep passes it) |
| two Edges of E tangent at a Vertex | `FaceAlgorithmsVertexRef::joint` | the tolerance of the Vertex (angle times lever) |
| the distance of an inner point from E against r | `compare_with_tolerance(d, r, tol)` | the sum of the tolerances of the Face and of the nearest Edge, at least `LINEAR_RESOLUTION` (`larger_tolerance`); `Within` keeps the piece |
| everything the arrangement compares | its own | its own |

### Reused functions

`GeometricAlgorithmsCurve::sweep_along` (the tube), `SweepMotion::new`, `SweepMotion::minimizing`, `SweepMotion::plane_crossing` (the fold), `FaceAlgorithmsVertexRef::joint` (tangent joints), the arrangement of `pm-operations` (`Participants`, `ParticipantSpec`, the table and the stamping, phases 1 to 5), `GeometricAlgorithmsCurve::project` (the distance), `OperationsWorld::delete_faces`, `OperationsWorld::merge_faces_along`, the namer of `pm-features`.

### New functions

| Crate | Function | What it does |
|---|---|---|
| `pm-geometric-algorithms` | `GeometricAlgorithmsCurve::smallest_bend_radius(t0, t1) -> f64` | the smallest radius of curvature over the range: ∞ for a Line, R for a Circle, b²/a for an Ellipse whose range holds an end of its major axis (else at the nearer end of the range), and for other Curves the largest curvature found per span by its extremes (where the derivative of κ vanishes) and the ends, as the earlier code base reported it; for the datum of `Folds` only, so it decides nothing |
| `pm-operations` | `OperationsWorld::pipe_cut` with `PipeCutError` and `PipeCutRim` (what the naming callback is given: the Face and the source) | the operation above |
| `pm-operations`, module `pipe_cut` (private) | the zone sheet: the cells, the cone of a sphere cell from the tangents | concepts of this module only |
| `pm-features` | `PipeCutFeature`, `OperationKind::PipeCut`, `OperationError::PipeCut(PipeCutError)`, `ParameterError::{NoEdges, EdgesOnSeveralBodies, NothingLeft}` | the feature |
| `pm-naming` | `Token::PipeCut` | the feature token |
| `pm-api` | `FeatureFile::PipeCut` | the file format |
| `pm-testing` | `Builder::pipe_cut` in the translator | see [Translation](#translation-of-old-files) |

`NoEdges` and `EdgesOnSeveralBodies` are shared with Lip/Groove ([lip.md](lip.md)).

## Contracts

**`OperationsWorld::pipe_cut`**

- *Preconditions:* `body` is a Body of the world; `edges` is not empty, sorted, each once, every one an Edge of `body`; `radius` is finite and > 0.
- *Postconditions:* every Face of the result is a piece of a Face of `body` on its Surface with its facing; every point of it lies at a distance ≥ r − tol from E; every boundary Edge of the result that `body` did not have lies at the distance r from E within its tolerance; the Faces of `body` out of reach of the zone are unchanged (same IDs). An empty list means that nothing remains.
- *Errors (`PipeCutError`), each a code with data for the UI:*

| Variant | Data | When |
|---|---|---|
| `Folds` | the Edge, the smallest radius of curvature of the Edge in mm | the tube about the Edge folds or is not proven not to fold |
| `UnsupportedEdge` | the Edge | the Curve of the Edge is no spine a sweep can carry |
| `IntersectionFailed` | the pair, the error of the intersection | as for knitting and the boolean, from `ArrangementError` |
| `ToleranceExceeded` | the position, the tolerance | as there |
| `BelowMinimumSize` | the two Vertices | as there |
| `SeamedRing` | the Edge | as there |
| `NoRing` | the Face | as there |

The world is unchanged by an error.

**`PipeCutFeature`**: the errors of the [table of the chosen objects](#the-chosen-objects), `NothingLeft`, `Operation(PipeCut(…))`, `Reference` for a reference that does not resolve, `Check` for a result below the minimum size.

## Costs

For n Edges in E, m Vertices of E, F Faces of B within reach of the zone and k cut curves:

| Step | Cost | Memory |
|---|---|---|
| folds | per Edge one `plane_crossing` over its range (interval arithmetic, refined where it is not decided) | none kept |
| zone sheet | per Edge one sweep Surface (an `Arc`, closed forms for Lines and Circles), per Vertex one Sphere and its arcs | O(n + m) Faces and Edges, removed at the end |
| arrangement | the candidate pairs from box trees, O((F + n + m) log(F + n + m) + pairs); per pair an intersection, closed forms for a Plane, Cylinder or Sphere against a Cylinder, Torus or Sphere, marched otherwise; the self pairs of the zone are the cells of neighbouring Edges and Vertices, O(n + m) | the cut curves and the pieces of the Faces |
| selection | per piece one query of the tree of the Edges of E and one projection per Edge whose grown box holds the point | none kept |
| removal | `delete_faces` and `merge_faces_along` over the pieces | |

Faces of B out of reach are shared with the input (the arena shares unchanged subtrees) and cost nothing. Inner loops allocate nothing beyond what the arrangement allocates.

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

i18n keys, English and German: `token.PipeCut` ("Pipe Cut"), `tip.pipeCut`, `pipeCut.section`, `pipeCut.edges`, `pipeCut.edgesHint`, `pipeCut.faces`, `pipeCut.facesHint`, `pipeCut.radius`; the errors `error.Operation.PipeCut.Folds` ("{o0} bends too tightly for this radius: it must be smaller than {n0} mm."), `error.Operation.PipeCut.UnsupportedEdge`, `error.Operation.PipeCut.IntersectionFailed` and the other failures of the arrangement as for Knit, `error.Parameter.NoEdges`, `error.Parameter.EdgesOnSeveralBodies`, `error.Parameter.NothingLeft`. The texts of the earlier code base (`pm.pipeCutPath` "Ball path", `pm.pipeCutHint`, `err.pipeCutRadius`, …) are a starting point, rewritten in the vocabulary of this UI. The protocol type of the parameters is generated from Rust as for every feature.

## Translation of old files

The translator (`kernel/crates/testing/src/fwpart.rs`, a branch `"pipeCut" => self.pipe_cut(f)` beside `deleteFace`):

| Old field | New | Default, difference |
|---|---|---|
| `id` | the name drawn with `new_feature_name(Token::PipeCut)`; `features[id]` records it | |
| `radius` | `radius` | absent: 0, which fails with `LengthNotPositive` as the old one failed with `invalidValue` |
| `edges` (`{faces, at}`) | `edges`, each by `Builder::edge` | |
| `faces` (names) | `faces`, each name by `Builder::faces` (a name may be several Faces of this kernel) | where one old Face is several Faces here, the Edges between them were no Edges of the old Face: the translator passes the Edges of the boundary of their union in `edges` instead of the Faces |
| the old Body (the solid, or the sheet under a key of `surfaces`) | the Body of the references | the old key is removed from `surfaces`, the sheets of the result are inserted under the `id` of the feature, also where the old Body was a solid (as the old feature stored its result under its `id`) |

What the translator needs from the located block: the interior points of every Face named in `faces` and in the `faces` of the edge references (`face_points`), and the middle of every Edge (`at`). Nothing else.

**Old errors and new codes:**

| Old | New |
|---|---|
| `invalidValue` (radius ≤ 0) | `Parameter.LengthNotPositive` |
| `missingReference` (nothing chosen, a reference unresolved) | `Parameter.NoEdges`; a reference that does not resolve fails in the translator (`Query`) |
| `pipeCutOneBody` | `Parameter.EdgesOnSeveralBodies` |
| `pipeCutRadius` with `max` (the largest fold-free radius, floored to 0.01) | `Operation.PipeCut.Folds` with the smallest radius of curvature (not floored; the UI rounds) |
| `pipeCutNothingLeft` | `Parameter.NothingLeft` |
| `pipeCutFailed` | the failure of the arrangement |

**Where the result differs from the old one:**

| Case | Old | New |
|---|---|---|
| a radius past the bend of an Edge (the saddle from 3.08 mm, a circle with r > R) | built for some radii, by chance and not under every motion; refused for others | refused with `Folds` for every such radius (open point 1); the old parts with such a cut (`pipe-cut-saddle-folding-pipe`, r 8; to be measured: `thicken-ring-walls`, `delete-fill-thicken-wall`) stop there |
| a closed Edge | split into two halves, two tubes joined at the split | one closed tube, no cell at its Vertex, which is a tangent joint of the Edge with itself |
| the tangent joints of a chain | the tangent of the tube corrected and blended along the path | none needed: the tubes share their normal circle |
| everything else | the pieces whose samples lay mostly inside the tool dropped | the pieces whose inner point lies within r dropped: the same pieces where the old samples agreed |

Old parts whose pipe cut failed and is followed have it suppressed, by the general rule of the translator.

## Tests

### Unit tests (`pm-operations`, module `pipe_cut`; `pm-geometric-algorithms`)

- The cells: a straight Edge gives a Cylinder, a circular one a ring Torus, an Ellipse and a NURBS Curve a sweep Surface; the Cylinder and the Torus against the sweep Surface of the same circle (the special cases against the general case: the same points within the linear resolution, the same areas of the cut Faces).
- Sphere cells: an end gives a hemisphere; a corner of 90° a lune whose poles lie on the line of t₁ × t₂; two tangent Edges no cell; a corner of a cube with its three Edges an octant; three tangents that leave no direction behind them no cell.
- Folds: a circle of R = 10 with r = 9.99 builds; r = 10 and r = 12 give `Folds` with 10; an Ellipse with semi-axes 10 and 5 gives `Folds` from r = 2.5 with 2.5; `smallest_bend_radius` of a Line, a Circle, an Ellipse over ranges with and without an end of the major axis, and of a NURBS Curve against sampled curvatures.
- The selection: a piece at exactly r (a Face on a Cylinder of radius r about a chosen Edge) is kept; slightly inside, removed; slightly outside, kept.
- A Face the zone touches along a line stays one Face after the cut.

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
| Edges of two Bodies | `EdgesOnSeveralBodies` |
| every part above mirrored, and moved by a rigid motion | the same areas: no result depends on the handedness or the position |

### Translated old parts

`pipe-cut-crossing-cylinders` (r 0.4 about F5.B0), `pipe-cut-saddle-closed-edge` (r 2; needs the tube about an intersection Curve), `pipe-cut-saddle-folding-pipe` (r 8: `Folds` with 3.08), `fill-chain-with-sliver-gaps` (boundary Edges of sheets, r 0.5), `fillet-fill-pocket-rim` (r 2, 8 Edges), `fill-over-draft-band` (Edges and Faces), `thicken-ring-walls`, `delete-fill-thicken-wall`, `fillet-thickened-fill-walls`, `fill-bumpy-strip`: translated and regenerated; the areas of the kept Faces against those the old code base reports for the same file.

## Open points

1. **Folds.** The rule defines the result past the bend of an Edge (the trimmed envelope of the balls), the construction is missing. The trimmed envelope is a construction of its own (the envelope up to its cuspidal Edge, trimmed where it meets itself), to be planned when a part needs it.
2. **Tubes about the Curves of intersections.** The sweep takes no Curve on a Surface that is no helix as its spine (`SweepError::UnsupportedPath`). Most Edges an old pipe cut runs along are of that kind: the seams of booleans, the rims of fills and of thickened walls; the saddle Edge is one. Without it the pipe cut is refused with `UnsupportedEdge` on those Edges. *Recommendation:* extend `SweepMotion` to spines on Surfaces (the fourth derivatives of such a Curve and the frame that does not turn about its tangent along it), the general case of the sweep, before the pipe cut is built, rather than a tube of its own.
3. **Several Bodies.** *Recommendation:* keep the rule of the earlier code base (one Body, `EdgesOnSeveralBodies`). Cutting each Body by the zone of its own Edges would be a later extension that changes no result of one Body.
4. **Names of the new rim Edges.** By the namer from their one Face alone, a Face cut along two Edges gets two rims that only their location tells apart. *Recommendation:* `Boundary(Face, Edge or Vertex of E)` as above.
5. **The radius reported with `Folds`.** It needs `smallest_bend_radius`, a new function whose only use is that datum. *Recommendation:* build it: the user needs the number to choose a radius, as the earlier code base offered it in its dialog.
6. **The Edges between two chosen Faces.** The earlier code base cut along every Edge of a chosen Face, also one between two chosen Faces. *Recommendation:* keep it; a user who picks two neighbouring Faces of a rim sees their common Edge cut along as well, which the page says in its hint.

## Links to add

- README.md, the list of features: an entry "Pipe Cut" with the rule in one sentence and a link to this document.
- [surface-features.md](../surface-features.md), Delete Face and Trim Surface: a link to this document (a feature that makes sheets of a solid).
- [sweep.md](../sweep.md): this document as a user of the tube about an Edge, and of open point 2 as a reason to take spines on Surfaces.
- [edge-sweeps.md](edge-sweeps.md) links here already.
