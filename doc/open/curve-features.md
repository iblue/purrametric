# Curve features: construction curves made from other objects

Status: draft, not signed off.

This document specifies what a curve feature is in the kernel: a feature whose result is one construction curve in the state, made from other objects (a circle, a sketch, Faces, Edges, other curves). It decides how the curve is stored, named, referenced and selected, and how every feature that takes a curve takes it. The two curve features of the earlier application are specified on top of it: Project Curve in [project-curve.md](project-curve.md) and Edit Curve in [edit-curve.md](edit-curve.md). The Helix, the first curve feature of the kernel, is in [space-curves.md](../space-curves.md) (principle 3); the sweep along a curve is in [sweep.md](../sweep.md); Convert of a curve into a sketch is in [sketch-outside.md](../sketch-outside.md); meowNURBS guides are in [meownurbs.md](../meownurbs.md).

## Goal

1. **Compatibility.** A `.fwpart` file of the earlier application with `projectCurve` and `editCurve` features opens and builds the same curves, and the same sweeps, planes and sheets built on them. In the test corpus of the earlier application, curve features are taken by: sweep paths (to a Helix 37 times, to a Project Curve 23 times, to an Edit Curve 2 times), planes normal to a curve at its start (to a Project Curve 23 times, to an Edit Curve 2 times), and surface extrudes of curves (to an Edit Curve 4 times). The distinct curve features are 5 Edit Curves and 3 Project Curves; the rest are copies and probe variants.
2. **One object.** Wherever a feature takes a curve, a curve feature is one object: the path of a sweep, a guide of a loft or a meowNURBS fill, the curve of a plane normal to a curve, the curve of a construction point, Convert into a sketch, the curve a sketch point pierces, the input of an Edit Curve, the source of a Project Curve.
3. **One representation.** Helix, Project Curve and Edit Curve share one representation, as will later curve features (a composite curve, a curve through points, an intersection curve). Those later features are not specified here.

## Principle

### 1. A curve feature makes one construction curve

A curve feature puts exactly one construction curve into the state: an object of the state, not of the World, as the Helix already is ([space-curves.md](../space-curves.md), principle 3). It is not a Body: the topology has no wire Bodies (`BodyKind` is Solid or Sheet), and the curve needs no topology. Its consumers take curves, not Edges, and its ends and joints are named points of the state, not Vertices.

The curve is not consumed. A feature that uses it leaves it in the state, as sketches and construction planes stay. Hiding or showing it changes nothing built on it.

Rejected: a wire Body per curve feature. It would need wire Bodies in the topology, their checks and their naming, only to give the curve Vertices. The named points of principle 4 give the same thing without them.

### 2. The curve is a chain of smooth pieces

The geometry of the curve is a `CurveChain`: pieces end to end, open or closed. Each piece is a curve of the kernel over a range, and is C2 over that range. Every NURBS of the kernel is C2 by the invariant of `KnotVector` (no inner knot above degree − 2); lines, circles, ellipses and curves on surfaces are smooth.

**Every place where the curve is not C2 is a joint between two pieces.** That covers a corner (the tangent jumps), a jump of curvature (tangent arcs, the knots of a degree 2 B-spline, a projection crossing from one Face onto another) and a knot whose multiplicity is above degree − 2. A joint may also be C2. That happens where two pieces come from different sources, e.g. a projection crossing an Edge between two Faces of one Surface. The pieces are what the feature makes, and a joint is wherever two of them meet.

The kind of each joint follows from the one rule of the kernel, `ChainPiece::joint_with`: the angle between the tangents times the length of the shorter piece, against the tolerance of the joint. The result is `Tangent`, `Corner` or `Reversal`. A `Reversal` is a curve that turns back on itself. No consumer can follow it (a sweep frame, a plane normal), and every curve feature refuses it (`Curve.TurnsBack` with the point). A closed curve ends where it starts, within the linear resolution, and the joint there is a joint like any other.

No piece is a sliver (`is_sliver` over its range). Each feature establishes that by its rule for where pieces end: a projection ends its pieces at the groups of the arrangement, which merge ends within their tolerances; a rebuild ends its pieces at kept corners and knots, which lie more than the parameter resolution apart.

Rejected: one curve per feature, in a single NURBS with C0 and C1 knots, as the earlier application held it. The kernel holds no such NURBS (see [spline-kinks.md](../spline-kinks.md): splines of a file with such knots become pieces too). Every consumer would also have to find the joints again: the sweep for its mitres, Convert for its points, a plane for its tangents.

### 3. Direction and parameter

The curve runs from its start to its end, piece by piece. Each curve feature states which way its curve runs, by a rule on its sources:

- the Helix runs from its start on the circle;
- a Project Curve runs as its source runs;
- an Edit Curve runs as its input chain runs, from its first input curve.

The parameter of the chain is that of `CurveChain` (each piece in its own parameter, mapped rationally and linearly into the chain). Consumers that need lengths take `MeasuredChain`.

### 4. Names

- **The curve** is named after its feature, as the Helix is today.
- **A piece** is named after the whole curve with a `Piece` link whose key is `Evidence::Around` of what bounds its two ends in the sources. Pieces with equal evidence are ranked along the curve. This is the rule of Edge pieces and sketch pieces (`edge_piece.rs`, `pieces.rs`), applied to the curve. What bounds an end is something the feature can name: an Edge or Vertex of a Face, a point of a sketch, a Vertex of an input Edge, the start or end of a source. Where a bound has no name of its own (a knot of a degree 2 rebuild), the pieces are told apart by their rank alone. A curve of one piece has no pieces: its only piece is named as the curve, as an Edge without a cut is its own only piece.
- **A point** of the curve (its start, its end, a joint) is named by its place in the chain. The start is `Created { creator: curve, role: Start }`. The end of an open curve is `Created { creator: curve, role: End }`. Every other joint is named by the two pieces around it (`Name::vertex`), as a Vertex is named by the Faces around it. A closed curve has no end; its start is the joint where the chain starts.

The sweep names its Faces after the pieces of its path (`SketchPath::entities`, one name per piece), so these names reach every Face built along the curve. For a Helix (one piece, named as the feature) nothing changes.

### 5. References and selection

- **The whole curve:** `EntityKind::Curve`, `Located::Curve(index)`, as today. A reference to a name resolves to every curve that shares a root with it (`State::locate`).
- **Its points:** a new kind, `EntityKind::CurvePoint`, `Located::CurvePoint(curve, index)`, with the index along the chain. Every field that takes a point takes it: `PointChoice::KINDS`, the construction point, the references of the moves of an Edit Curve, Convert of a point. The old plane normal to a curve at its start or end needs exactly this (see Translation).
- **Its pieces** are named but not picked. A field that takes a piece (`CurvePiece`, like `EdgePiece`) is an open point.

### 6. Every feature that takes a curve takes the chain

A consumer takes the whole chain, as it takes a chain of Edges. It takes the pieces with their names, and the joints with their names, where it needs points.

| Consumer | Takes a construction curve today | Change |
|---|---|---|
| Sweep path (`SweepFeature::PATH_KINDS`) | yes, as one curve (`SketchPath::of_curve`); joined with sketch paths by `SketchPath::joined`, which refuses a closed path | takes the chain (`SketchPath::of_chain`, new), with one name and one direction (`Curve::turning_axis` per piece) per piece. A closed curve alone is a closed path. Joining with other paths stays as it is. |
| Convert in space, Convert into a planar sketch (`State::construction_curve_source`) | yes, one source | one `CurveSource` per piece, its ends keyed by the names of the curve's points, so the pieces share their joints as Edges share Vertices |
| Convert into a Surface Sketch flat | refused (`NotOnFaces`) | unchanged |
| A sketch point that pierces a curve | yes, one curve | every piece; one pierce per piece found, as for a chain of Edges |
| Plane normal to a curve (`PlaneDefinition::NormalToCurve`) | no (Edge, SketchEntity) | takes `Curve`; its point takes `CurvePoint` |
| Construction point on a curve (`PointFeature::CURVE_KINDS`) | no (Edge, SketchEntity) | takes `Curve` |
| Loft guides | no (SketchEntity, Edge) | takes `Curve` |
| meowNURBS boundary and guides (`meownurbs.rs` KINDS) | no | takes `Curve`: a `BoundaryCurve` per piece, which `BoundaryCurve::chains` joins again |
| Planar surface (`planar_surface.rs` KINDS) | no | takes `Curve` (a closed planar curve bounds a Face) |
| Extrude of curves into a sheet (the old `surfaceExtrude` with `curves`) | no: Extrude takes the profile of a planar sketch only | an open profile of curves (Edges and curves) extruded into a sheet. This is a change to Extrude that 4 old files need; it is not specified here (open point 3). |
| Edit Curve input | (new) | Edge, EdgePiece, SketchEntity, SketchPiece, Curve |
| Project Curve source | (new) | SketchEntity, Curve |
| Helix circle (`HelixFeature::CIRCLE_KINDS`) | no | unchanged |

The fields that take "any curve" (Edit Curve input, loft guides, meowNURBS, plane normal, construction point) share one constant of kinds, `CURVE_KINDS = [Edge, EdgePiece, SketchEntity, SketchPiece, Curve]`, defined in `reference.rs`. Today each feature has its own list (open point 4).

### 7. The Helix is a curve feature of one piece

The Helix becomes a chain of one piece (`Curve::Surface(helix)` over [0, 1]) named as the feature, with the points Start and End. Its geometry, its direction and the screw the sweep takes from it (`Curve::turning_axis`, the axis) do not change.

### Table of cases

| Case | Result | Follows from |
|---|---|---|
| A curve of one smooth piece (Helix, an exact projection onto one Face, a rebuild without kept corners of degree ≥ 3) | one piece named as the curve; points Start and End | 2, 4 |
| A curve with a corner | two pieces, joint `Corner`, named by the pieces | 2, 4 |
| A curve with a jump of curvature (a projection across a crease, the knots of a degree 2 rebuild) | pieces, joint `Tangent` | 2 |
| Two pieces from different sources that join C2 | two pieces, joint `Tangent` | 2 |
| A joint that turns back (`Reversal`) | the feature fails, `Curve.TurnsBack` with the point | 2 |
| A closed curve | closed chain; the start is a joint named Start; no End | 2, 4 |
| A closed curve of one piece | one piece, one point (Start) | 2, 4 |
| The curve as a sweep path, alone | the chain as a path, closed or open; Faces named after the pieces | 6 |
| The curve as a sweep path with a corner between curved pieces | the sweep fails with `PathCorner` ([sweep.md](../sweep.md)): a limit of the sweep, not of the curve | 6 |
| A plane normal to the curve at its start | `NormalToCurve { curve, point: CurvePoint(Start) }` | 5, 6 |
| A reference to a piece | not offered (open point 2) | 5 |
| The curve feature fails | no curve in the state; a feature that takes it fails with `Reference` for that reference | as every feature |
| The curve feature is suppressed or rolled back past | no curve in the state | as every feature |
| The curve is hidden | not drawn; nothing built on it changes | 1 |

## Feature definition (common part)

**State.** `CurveEntry` changes from `{ name, curve, t0, t1 }` to:

- `name: Name` — the curve.
- `chain: CurveChain` — the pieces in the direction of the curve.
- `pieces: Vec<Name>` — one name per piece, in the order of `chain`.
- `points: Vec<Name>` — the names of the points: the start, the joints in order, and the end of an open chain. That is n + 1 for an open chain of n pieces and n for a closed one.

Invariant (established by `CurveEntry::new`, which every curve feature calls): no joint of `chain` is a `Reversal`; no piece is a sliver; `pieces` and `points` have the lengths above; the names are distinct. `State::push_curve` takes the entry. `State::curve_of(Located::Curve)` returns the chain; `State::box_of` the union of the pieces' boxes; `State::locate` and `State::candidates` find `CurvePoint` too.

**Parameters, references.** Each feature's own (see its document). All references go through `Regeneration::resolve_among` with the feature's kinds.

**Regeneration.** A curve feature computes its curve from the state before it, every time, and stores no geometry: what a user changed by hand (the moves of an Edit Curve) is stored as data relative to sources, never as absolute control points. When a source changes, the curve follows by its rule; each feature's document says what follows how.

**Suppression and rollback** are those of every feature: a suppressed curve feature, or one after the rollback bar, puts no curve into the state, and a feature that takes it fails with `Reference` for that reference.

**File.** Each feature gets its `FeatureFile` variant (`ProjectCurve`, `EditCurve`) next to `Helix`, and the reference kinds gain `KindFile::CurvePoint`. A file of an older kernel version is read unchanged: a Helix in it is a curve of one piece.

**Protocol.** `CurveDisplay { name, polyline, middle }` gains `points: Vec<(NameId, [f64; 3])>`, the named points of the curve, for picking and for drawing them as markers when a field takes points. The polyline runs over the whole chain (the pieces are joined, so one polyline). The tessellation is per piece, so a joint is always a vertex of the polyline. The page of each feature gets its report in `Previewed` (see the features).

## Algorithm (common part)

Reused, not rewritten:

- `CurveChain`, `ChainPiece::joint_with`, `JointKind`, `MeasuredChain` (pm-geometry): the chain, its joints, its lengths.
- `BoundaryCurve::chains` (pm-operations) and `State::curve_chain` (pm-features): curves of any kind joined into chains at their ends, within the sum of their tolerances. Edit Curve and Project Curve join their inputs with it.
- `ChainCarriage` (pm-geometry): the frame along a chain that does not turn about the tangent.
- The cut of a B-spline into its C2 pieces at knots of too high multiplicity, which today is `Cut` in `pm-exchange` (`kinks.rs`). It moves down into pm-geometry as a method of `Nurbs` (`Nurbs::smooth_pieces`), and the STEP reader calls it there: one cut, not two. Edit Curve and the rebuild of Project Curve need it.

New, in the crate of the type they work on:

- `CurveEntry::new` (pm-features): checks the invariant and names the points by principle 4.
- `SketchPath::of_chain(chain, names, directions)` (pm-sketch): a path of a chain whose pieces have names. `SketchPath::of_curve` becomes its case of one piece.
- `Located::CurvePoint`, `EntityKind::CurvePoint`, `KindFile::CurvePoint` (pm-features, pm-naming, pm-api).
- `State::curve_point(curve, index) -> Vec3`.

Tolerances: joints are classified by `joint_with` with the tolerance of the joint. For pieces the feature made itself, that is the linear resolution. For pieces taken from Edges, it is the sum of the tolerances of the two ends (the rule of `BoundaryCurve::chains`). `Within` belongs to `Tangent`: within the tolerance the tangents cannot be told apart.

## Contracts

Common errors (a new group `FeatureError::Curve(CurveFailure)`, like `FeatureError::Subd`, codes `Curve.<Variant>`):

- `Curve.TurnsBack { at: Vec3 }` — a joint of the curve turns back on itself.

Each feature adds its own variants to `CurveFailure` (see its document). Errors of references are the common `Reference` errors.

## Costs

A curve of n pieces holds n curves (a NURBS shared by `Arc`, a line, circle or ellipse inline) and 2n + 1 names (each a shared node of about 16 bytes). A realistic part has a few curve features of a few to some tens of pieces each, which is negligible next to the World. `State::locate` for a `CurvePoint` is O(curves · points) name comparisons. A consumer taking the chain costs what it costs for a chain of Edges.

## UI

- **Registry.** Each curve feature is a feature module (`helix-feature.tsx` is the pattern): `project-curve-feature.tsx` and `edit-curve-feature.tsx` in `app/packages/ui/src/features`, registered in the registry. The frame knows none of them.
- **Hide and show.** The commands `command.hideHelix` and `command.showHelix` become `command.hideCurve` and `command.showCurve`, with the tips `tip.hideCurve` and `tip.showCurve`, for every curve feature (open point 5).
- **Selection.** The viewer's `ModelPickKind` `'curve'` picks a whole curve. A new `'curvePoint'` picks its points, drawn as markers where a field takes points.
- **Hints.** The hints of fields that now take curves mention them, e.g. `sweep.pathHint`: "Pick lines, arcs, ellipses and splines of sketches or a curve feature that form a chain."
- **The UI computes no geometry:** polylines, points, frames, control points and deviations come from the kernel.

## Translation of old files (common part)

Old curve references (`CurveRef`), wherever they occur:

| Old | Meaning | New |
|---|---|---|
| `{"kind": "edge", "faces": [...], "at": [x, y, z]}` | an Edge by its two Faces and a point | the Edge, located as the translator locates Edges (`old_edge`, `located.faces`) |
| `{"kind": "sketchCurve", "sketch": id, "entity": id}` | an entity of a sketch | the translated entity |
| `{"kind": "curve", "id": id}` | a curve feature (Edit Curve, Project Curve, Helix, axis) | `Curve` of the translated feature |

Old consumers of curve features:

| Old | New | Needs |
|---|---|---|
| `sweep` with `path: {"kind": "curve", "id"}` | Sweep with a path reference of kind `Curve` | the sweep translator to accept the kind (today it refuses every path but a sketch); `SketchPath::of_chain` |
| `plane` with `mode: "normal"`, `path: id` of a curve feature, `atEnd` (default false) | `PlaneDefinition::NormalToCurve { curve: Curve(id), point: CurvePoint(Start or End) }` | `CurvePoint`; NormalToCurve taking `Curve`; the plane translator to handle mode `normal`. The old plane's z is the tangent at that end, and its x is the normal of the curve's plane where the curve is planar. The sketch on the plane is placed by its located frame, as every translated sketch is. |
| `surfaceExtrude` with `curves: [{"kind": "curve"}]` | Extrude of an open profile of curves | the change to Extrude (open point 3) |
| `helix` | Helix | the Helix translator (missing today) |
| `sketch3d` entity `ref` to a curve feature | — | none in the corpus; 3D sketches have no references to the model yet |
| `split line` with a curve, `fill` and `loft` guides of kind curve | — | none in the corpus |

The old `st.curves` also held reference axes (`is_axis`). They are not curve features and are not part of this translation.

`name`, `num`, `visible` and `userHidden` of an old curve feature are not geometry: the feature is hidden where the old one was invisible.

What the translator needs from the `located` block, for every old curve feature: the curve as the earlier application built it, as `located.curve = { points, closed, length }` (points sampled along it), so that the part test compares the translated curve with it. Today the old curve features have no `located` block at all; the exporter of the earlier application must add it (see each feature for its fields).

## Tests

Unit tests:

- `CurveEntry::new`: the names of the points of an open chain of 3 pieces, of a closed chain of 3 pieces, of a closed chain of 1 piece; a `Reversal` is refused; a sliver piece is refused.
- `SketchPath::of_chain`: a closed curve as a closed path; one name and one direction per piece; the case of one piece is `of_curve` (special case against general).
- `Located::CurvePoint`: resolves, names, survives a regeneration with the same sources; is in `State::candidates`.
- `Nurbs::smooth_pieces` (moved): a cubic with a double knot gives two pieces, a quadratic with simple knots gives Bézier pieces, a C2 spline gives itself; the STEP tests of `kinks.rs` keep passing.
- Consumers: a sweep along a curve of two pieces with a corner of straight pieces (mitre); a plane normal to a curve at Start and at End; Convert of a curve of three pieces gives three sketch curves sharing two points.

Part tests: those of [project-curve.md](project-curve.md) and [edit-curve.md](edit-curve.md); the existing Helix part tests stay unchanged.


## Open points

1. **Representation (decision).** Recommended: one `CurveEntry` per feature holding a chain (this document). Alternative: one `CurveEntry` per piece, linked by naming roots. That keeps `CurveEntry` as it is, but every consumer has to gather the pieces again and order them, and closed curves have no place.
2. **References to pieces.** Recommended: not now. The compatibility goal does not need them; add `CurvePiece` when a field needs a part of a curve (a sweep along part of a projection).
3. **Extrude of curves.** 4 old files extrude an Edit Curve into a sheet (`surfaceExtrude` with `curves`). Recommended: a change to Extrude that takes an open profile of Edges and curves, in its own document. It is a dependency of compatibility, not of the curve features.
4. **One constant of curve kinds.** Recommended: `CURVE_KINDS` in `reference.rs`, used by every field that takes any curve, so that a new curve kind reaches all of them at once. The sweep path, which takes no Edges today, stays separate until the sweep takes Edges (a separate change, [sweep.md](../sweep.md)).
5. **Hide and show commands.** Recommended: one pair for all curve features (`command.hideCurve`, `command.showCurve`) in place of the Helix's own pair.
6. **The error group.** Recommended: `FeatureError::Curve(CurveFailure)`. Alternative: the variants in `ParameterError`, where the Helix's errors are; that enum is already long and mixes every feature.

## Links to add

For the coordinator, in existing files:

- [space-curves.md](../space-curves.md), in its open points, where Project Curve and Edit Curve "come later as curve features of their own": link to this document, [project-curve.md](project-curve.md) and [edit-curve.md](edit-curve.md). In principle 3 (the Helix as a construction curve): link to principle 7 here.
- [surface-sketch.md](../surface-sketch.md), where "A projection of a planar sketch along a direction ... is the Projected Curve, a feature of its own (later)": link to [project-curve.md](project-curve.md).
- [sweep.md](../sweep.md), where the path is described: a path may be a curve feature, see principle 6 here.
- [meownurbs.md](../meownurbs.md), guides and boundary: curve features, see principle 6.
- [spline-kinks.md](../spline-kinks.md): its `Cut` moves into pm-geometry (Algorithm here).
- README.md, list of documents: this document, [project-curve.md](project-curve.md), [edit-curve.md](edit-curve.md).
