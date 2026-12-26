# Curve features: construction curves made from other objects

Status: signed off, built with Project Curve ([project-curve.md](project-curve.md)) and Edit Curve ([edit-curve.md](edit-curve.md)); the Extrude of curves in space is built as a change of Extrude ([surface-features.md](surface-features.md#extrude-a-profile-of-curves-in-space), row 17 of [fwpart-compatibility.md](fwpart-compatibility.md)). Where the code deviates from the text below, the section [As built](#as-built) says how.

This document specifies what a curve feature is in the kernel: a feature whose result is one construction curve in the state, made from other objects (a circle, a sketch, Faces, Edges, other curves). It decides how the curve is stored, named, referenced and selected, and how every feature that takes a curve takes it. The two curve features of the earlier application are specified on top of it: Project Curve in [project-curve.md](project-curve.md) and Edit Curve in [edit-curve.md](edit-curve.md). The Helix, the first curve feature of the kernel, is in [space-curves.md](space-curves.md) (principle 3); the sweep along a curve is in [sweep.md](sweep.md); Convert of a curve into a sketch is in [sketch-outside.md](sketch-outside.md) and, into a Surface Sketch, in [surface-sketch.md](surface-sketch.md) (section 10); B-splines the kernel holds only as pieces are in [spline-kinks.md](spline-kinks.md).

## Goal

1. **Compatibility.** A `.fwpart` file of the earlier application with `projectCurve` and `editCurve` features opens and builds the same curves, and the same sweeps, planes and sheets built on them. Counted over the 640 part files of the earlier code base (top-level features): curve features are the path of a sweep (a Helix in 37 files, a Project Curve in 5, an Edit Curve in 2), the curve of a plane normal to a curve (a Project Curve in 5 files, an Edit Curve in 2, always at the start of the curve, never with `atEnd`), and the profile of a surface extrude (an Edit Curve in 3 files). 5 files hold a Project Curve (3 distinct features) and 5 an Edit Curve (3 distinct features).
2. **One object.** Wherever a feature takes a curve, a curve feature is one object: the path of a sweep, a guide of a loft or a meowNURBS fill, the curve of a plane normal to a curve, the curve of a construction point, Convert into a sketch, the curve a sketch point pierces, the input of an Edit Curve, the source of a Project Curve.
3. **One representation.** Helix, Project Curve and Edit Curve share one representation, as will later curve features (a composite curve, a curve through points, an intersection curve). Those later features are not specified here.

## Principle

### 1. A curve feature makes one construction curve

A curve feature puts exactly one construction curve into the state: an object of the state, not of the World, as the Helix already is ([space-curves.md](space-curves.md), principle 3). It is not a Body: the topology has no wire Bodies (`BodyKind` is Solid or Sheet), and the curve needs no topology. Its consumers take curves, not Edges, and its ends and joints are named points of the state, not Vertices.

A Sweep consumes the construction Curve of its path, including a Helix. Revolve likewise consumes the sketch of a drawn axis. Each input appears under its first consumer in the tree. The first use hides it, removing the last use shows it again, and intermediate edits preserve explicit visibility. The Curve stays in the state and can be reused. Other references to construction Curves leave them independent, as do references to Body Edges.

Rejected: a wire Body per curve feature. It would need wire Bodies in the topology, their checks and their naming, only to give the curve Vertices. The named points of principle 4 give the same thing without them.

Rejected: one entry of the state per piece, linked by the roots of their names. It keeps `CurveEntry` as it is, but every consumer has to gather the pieces again and order them, and a closed curve has no place; the sweep, the main consumer, takes one chain (`SketchPath`).

### 2. The curve is a chain of smooth pieces

The geometry of the curve is a `CurveChain` (pm-geometry): pieces end to end, open or closed. Each piece is a curve of the kernel (`Curve`: a line, a circle, an ellipse, a NURBS, a Curve on a Surface) over a range, and is C2 over that range. Every NURBS of the kernel is C2 by the invariant of `KnotVector` (no inner knot above degree − 2); lines, circles, ellipses and Curves on Surfaces are smooth.

**Every place where the curve is not C2 is a joint between two pieces.** That covers a corner (the tangent jumps), a jump of curvature (tangent arcs, the inner knots of a degree 2 B-spline, a projection crossing from one Face onto another) and a knot whose multiplicity is above degree − 2. A joint may also be C2. That happens where two pieces come from different sources, e.g. a projection crossing an Edge between two Faces of one Surface. The pieces are what the feature makes, and a joint is wherever two of them meet.

A feature whose result is B-spline data with such knots (the rebuild of [edit-curve.md](edit-curve.md)) never holds them as one NURBS: the kernel has none (`NurbsError::Multiplicity`). It cuts the data into its C2 pieces by the one cut of the kernel (Algorithm).

The kind of each joint follows from the one rule of the kernel, `ChainPiece::joint_with`: the angle between the tangents times the length of the shorter piece, against the tolerance of the joint. The result is `Tangent`, `Corner` or `Reversal`. A `Reversal` is a curve that turns back on itself. No consumer can follow it (a sweep frame, a plane normal), and every curve feature refuses it (`Curve.TurnsBack` with the point). A closed curve ends where it starts, within the tolerance of that joint, and the joint there is a joint like any other.

No piece is a sliver (`is_sliver` over its range). Each feature establishes that by its rule for where pieces end: a projection ends its pieces at the groups of the arrangement, which merge ends within their tolerances; a rebuild ends its pieces at kept corners and knots, which lie more than the parameter resolution apart. A piece may be short: what a consumer cannot build on (a sweep along a piece below the minimum size) fails there, with the piece named.

Rejected: one curve per feature, in a single NURBS with C0 and C1 knots, as the earlier application held it. The kernel holds no such NURBS (see [spline-kinks.md](spline-kinks.md): splines of a file with such knots become pieces too). Every consumer would also have to find the joints again: the sweep for its mitres, Convert for its points, a plane for its tangents.

### 3. Direction and parameter

The curve runs from its start to its end, piece by piece. Each curve feature states which way its curve runs, by a rule on its sources:

- the Helix runs from its start on the circle;
- a Project Curve runs as its source runs ([project-curve.md](project-curve.md), principle 3);
- an Edit Curve runs as its input chain runs, along its first input curve ([edit-curve.md](edit-curve.md), Algorithm 1).

The parameter of the chain is that of `CurveChain` (each piece in its own parameter, mapped rationally and linearly into the chain). Consumers that need lengths take `MeasuredChain`.

### 4. Names

- **The curve** is named after its feature, as the Helix is today.
- **A piece** is named after the whole curve with a `Piece` link whose key is `Evidence::Around` of what bounds its two ends in the sources. Pieces with equal evidence are ranked by their boxes in one split group. This is the rule of Edge pieces and sketch pieces (`edge_piece.rs`, `pieces.rs`), applied to the curve. What bounds an end is something the feature can name: an Edge or Vertex of a Face, a point of a sketch, a Vertex of an input Edge, the start or end of a source. Where a bound has no name of its own (an inner knot of a degree 2 rebuild), the pieces are told apart by their rank alone. A curve of one piece has no pieces: its only piece is named as the curve, as an Edge without a cut is its own only piece.
- **A point** of the curve (its start, its end, a joint) is named by its place in the chain. The start is `Name::created(curve, Start, [])`, the end of an open curve `Name::created(curve, End, [])`: the keys Convert already gives the ends of a construction curve (`State::construction_curve_source`). Every other joint is named by the two pieces around it (`Name::vertex`), as a Vertex is named by the Faces around it. A closed curve has no end; its start is the joint where the chain starts.

The sweep names its Faces after the pieces of its path (`SketchPath::entities`, one name per piece), so these names reach every Face built along the curve. For a Helix (one piece, named as the feature) nothing changes.

### 5. References and selection

- **The whole curve:** `EntityKind::Curve`, `Located::Curve(index)`, as today. A reference to a name resolves to every curve that shares a root with it (`State::locate`).
- **Its points:** a new kind, `EntityKind::CurvePoint`, `Located::CurvePoint(curve, index)`, with the index along the chain. Every field that takes a point takes it (`PointChoice::KINDS`): the planes through a point, the reference of a move of an Edit Curve, Convert of a point. The old plane normal to a curve at its start or end needs exactly this (see Translation).
- **Its pieces** are named but not picked. No field takes a part of a curve today; a kind `CurvePiece`, like `EdgePiece`, is added with the first field that does (a sweep along part of a projection).

### 6. Every feature that takes a curve takes the chain

A consumer takes the whole chain, as it takes a chain of Edges. It takes the pieces with their names, and the joints with their names, where it needs points. The conversion from an object of the state to its curves stays in one place: `State::curve_of` gives the one curve of an Edge, an entity or a piece; a new `State::curve_pieces(object)` gives the pieces of any curve object with their names (one for those, the chain's pieces for a construction curve), and `State::boundary_curves` is built on it, and with it `State::curve_chains` and `State::curve_chain`, which the tools of a cage join their curves with today and the curve features will. The meowNURBS fill and the planar surface, which make their `BoundaryCurve`s themselves, take the pieces of a `Curve` from the same function.

Each field keeps its own list of kinds and gains `Curve`. A constant of kinds shared by all fields that take "any curve" is not introduced: the lists differ in whether they take pieces of Edges and of sketch curves, which each field decides, and widening them is not part of this work.

| Consumer | Takes a construction curve today | Change |
|---|---|---|
| Sweep path (`SweepFeature::PATH_KINDS`) | yes, as one curve (`SketchPath::of_curve`); joined with sketch paths by `SketchPath::joined`, which refuses a closed path | takes the chain (`SketchPath::of_chain`, new), with one name and one direction (`Curve::turning_axis`) per piece. A closed curve alone is a closed path. Joining with other paths stays as it is. A piece that is a Curve on a Surface without the derivatives the sweep needs in closed form (`Curve::has_higher_derivatives`: every one but a straight line in the parameter plane of a Cylinder or a Cone, a helix, a circle or a generator) is swept along its spine, its fit in space with its points and tangents held at both ends, within `FIT_TRUE_ACCURACY` (`GeometricAlgorithmsCurve::spine`, built). A rational NURBS piece is taken by its higher derivatives from the quotient rule (built). Both are the rule of the sweep for its spines ([sweep.md](sweep.md), principle 6; [pipe-cut.md](pipe-cut.md#open-points), item 2). The other limits of the sweep stay its own: a piece along which the profile meets itself (`MeetsItself`, [sweep.md](sweep.md), principle 8), a Curve on a Surface that has those derivatives but is no helix about its direction (`UnsupportedPath`), a corner next to a curved piece (`PathCorner`). |
| Convert in space, Convert into a planar sketch (`State::construction_curve_source`) | yes, one source | one `CurveSource` per piece, its ends keyed by the names of the curve's points, so the pieces share their joints as Edges share Vertices |
| Convert into a Surface Sketch | refused (`NotOnFaces`) | a piece its feature made on a Face (`CurveEntry::on`: the Surface and the piece's curve in its parameter plane) whose Surface is that of one of the sketch's Faces is flattened through that curve, as [surface-sketch.md](surface-sketch.md) (section 10) signs off for a Projected Curve on the same Faces, whether the piece is an analytic Curve or a Curve on the Surface; every other piece is refused (`NotOnFaces`) |
| A sketch point that pierces a curve | yes, one curve | every piece; one pierce per piece found, as for a chain of Edges |
| Plane normal to a curve (`PlaneDefinition::NormalToCurve`: an Edge or an entity of a sketch) | no | takes `Curve`; its point takes `CurvePoint`. The plane stands at the place of the chain nearest to the point (a point of the curve itself is its own place), normal to the tangent there. At a `Corner` joint the curve has two tangents: `PlaneUndetermined` (exists). |
| Construction point on a curve (`PointFeature::CURVE_KINDS`: Edge, SketchEntity) | no | takes `Curve`: the share of the length of the whole chain (`MeasuredChain`) |
| Loft guides | no (SketchEntity, Edge) | takes `Curve` |
| meowNURBS boundary and guides (`MeowNurbsFeature::KINDS`) | no | takes `Curve`: a `BoundaryCurve` per piece, which `BoundaryCurve::chains` joins again |
| Planar surface (`PlanarSurfaceFeature::KINDS`) | no | takes `Curve` (a closed planar curve bounds a Face) |
| Extrude of curves in space into a sheet (the old `surfaceExtrude` with `curves`) | no: Extrude takes the profile of a planar sketch only (`ProfileInSpace`) | built as specified in [surface-features.md](surface-features.md#extrude-a-profile-of-curves-in-space): the profile of a surface takes Edges and `Curve` |
| Edit Curve input | (new) | Edge, EdgePiece, SketchEntity, SketchPiece, Curve |
| Project Curve source | (new) | SketchEntity, Curve |
| Helix circle (`HelixFeature::CIRCLE_KINDS`) | no | unchanged |
| Seed of a pattern or a mirror | the Helix, with sketches, planes and points | every curve feature, as the Helix |

### 7. The Helix is a curve feature of one piece

The Helix becomes a chain of one piece (`Curve::Surface(helix)` over [0, 1]) named as the feature, with the points Start and End. Its geometry, its direction and the screw the sweep takes from it (`Curve::turning_axis`, the axis) do not change.

### Table of cases

| Case | Result | Follows from |
|---|---|---|
| A curve of one smooth piece (Helix, a projection onto one Face, a rebuild of degree ≥ 3 without kept corners) | one piece named as the curve; points Start and End | 2, 4 |
| A curve with a corner | two pieces, joint `Corner`, named by the pieces | 2, 4 |
| A curve with a jump of curvature (a projection across a smooth Edge between two Surfaces, the inner knots of a degree 2 rebuild) | pieces, joint `Tangent` | 2 |
| Two pieces from different sources that join C2 | two pieces, joint `Tangent` | 2 |
| A joint that turns back (`Reversal`) | the feature fails, `Curve.TurnsBack` with the point | 2 |
| A closed curve | closed chain; the start is a joint named Start; no End | 2, 4 |
| A closed curve of one piece | one piece, one point (Start) | 2, 4 |
| The curve as a sweep path, alone | the chain as a path, closed or open; Faces named after the pieces | 6 |
| A piece that is a Curve on a Surface, as a sweep path | swept along its fit in space | 6 |
| A rational piece (an Edit Curve with a weight), as a sweep path | swept along it, its higher derivatives exact by the quotient rule | 6 |
| A NURBS piece whose tangent turns far, as a sweep path | swept as every piece, with one side Face per Edge of the profile; `MeetsItself` where it comes nearer to itself than the profile is wide ([sweep.md](sweep.md), sections 7 and 8) | 6 |
| The curve as a sweep path with a corner next to a curved piece | the sweep fails with `PathCorner` ([sweep.md](sweep.md)): a limit of the sweep | 6 |
| A plane normal to the curve at its start | `NormalToCurve { curve, point: CurvePoint(Start) }` | 5, 6 |
| A plane normal to the curve at a `Corner` joint | `PlaneUndetermined` | 6 |
| A reference to a piece | not offered | 5 |
| The curve feature fails | no curve in the state; a feature that takes it fails with `Reference` for that reference | as every feature |
| The curve feature is suppressed or rolled back past | no curve in the state | as every feature |
| The curve is hidden | not drawn; nothing built on it changes | 1 |

## Feature definition (common part)

**State.** `CurveEntry` changes from `{ name, curve, t0, t1 }` to:

- `name: Name` — the curve.
- `chain: CurveChain` — the pieces in the direction of the curve.
- `pieces: Vec<Name>` — one name per piece, in the order of `chain`.
- `points: Vec<Name>` — the names of the points: the start, the joints in order, and the end of an open chain. That is n + 1 for an open chain of n pieces and n for a closed one.
- `joints: Vec<Option<JointKind>>` — per point the kind of its joint (`ChainPiece::joint_with`), none at an end of an open chain.
- `tolerances: Vec<f64>` — per point the tolerance within which the pieces meet there (see Tolerances).
- `on: Vec<Option<PieceOnFace>>` — per piece, for a piece its feature made on one Face (a piece of a Project Curve that its rebuild did not replace): the name of the Face, its Surface and the curve of the piece in its parameter plane, in the parameter of the piece; none for every other piece. It is what a Convert source carries for an Edge (`CurveSource::faces`).

Invariant (established by `CurveEntry::new`, which every curve feature calls): the invariant of `CurveChain`; no joint of `chain` is a `Reversal`; no piece is a sliver; `pieces`, `points`, `joints`, `tolerances` and `on` have the lengths above; a piece lies on the Surface of its `on` over that curve; the names are distinct. The entry may be closed, which today's invariant ("its ends differ") excludes. `State::push_curve` takes the entry. `State::curve_pieces(Located::Curve)` returns the pieces with their names; `State::box_of` the union of the pieces' boxes; `State::locate` and `State::candidates` find `CurvePoint` too.

**Parameters, references.** Each feature's own (see its document). All references go through `Regeneration::resolve_among` with the feature's kinds.

**Regeneration.** A curve feature computes its curve from the state before it, every time, and stores no geometry: what a user changed by hand (the moves of an Edit Curve) is stored as data relative to sources, never as absolute control points. When a source changes, the curve follows by its rule; each feature's document says what follows how.

**Suppression and rollback** are those of every feature: a suppressed curve feature, or one after the rollback bar, puts no curve into the state, and a feature that takes it fails with `Reference` for that reference.

**File.** Each feature gets its `FeatureFile` variant (`ProjectCurve`, `EditCurve`) next to `Helix`, and the reference kinds gain `KindFile::CurvePoint`. A file of an older kernel version is read unchanged: a Helix in it is a curve of one piece.

**Protocol.** `CurveDisplay { name, polyline, middle }` gains `points: Vec<PointDisplay>` (a name and a position each, the type of the construction points), the named points of the curve, for picking and for drawing them as markers when a field takes points. The polyline runs over the whole chain (the pieces are joined, so one polyline). The tessellation is per piece, so a joint is always a vertex of the polyline. The page of each feature gets its report in `Previewed` (see the features).

## Algorithm (common part)

Reused, not rewritten:

- `CurveChain`, `ChainPiece::joint_with`, `JointKind`, `MeasuredChain` (pm-geometry): the chain, its joints, its lengths.
- `BoundaryCurve::chains` (pm-operations) and `State::curve_chains`, `State::curve_chain` (pm-features, in the module of the cage's geometry today, although nothing in them is of a cage): curves of any kind joined into chains at their ends, within the sum of their tolerances. Edit Curve and Project Curve join their inputs with them.
- `ChainCarriage` (pm-geometry): the frame along a chain that does not turn about the tangent.
- `GeometricAlgorithmsCurve::fitted` (pm-geometric-algorithms): the fit in space of a Curve on a Surface, for the sweep path.
- The cut of B-spline data into its C2 pieces at knots of too high a multiplicity. It exists once, as `Cut` in pm-exchange (`kinks.rs`), written over the degree, the knots and rows of homogeneous control points, before any NURBS is made of them, so that it serves curves and both directions of a surface. It moves down to pm-geometry beside `KnotVector` (it computes with knots and control points only), and the STEP reader calls it there: one cut, not two. It is not a method of `Nurbs`: a NURBS with such knots does not exist.

Changed, where it lives:

- `State::curve_chains` and `State::curve_chain` report their two failures (more than two curves at a point; none or several chains) as `SubdFailure::NotAChain` and `NotOneChain`, although they serve every tool that takes a chain. They return a failure of their own (`ChainFailure::Branch(curves)`, `ChainFailure::NotOne(first curves)`), which each caller maps onto the error of its feature: the tools of a cage onto `Subd.NotAChain` and `Subd.NotOneChain` as today (no code of the UI changes), the curve features onto `Curve.NotAChain` and `Curve.NotOneChain`.

New, in the crate of the type they work on:

- `CurveEntry::new` (pm-features): checks the invariant and names the points by principle 4.
- `State::curve_pieces(object)` (pm-features): principle 6.
- `SketchPath::of_chain(chain, names, directions)` (pm-sketch): a path of a chain whose pieces have names. `SketchPath::of_curve` becomes its case of one piece.
- `Located::CurvePoint`, `EntityKind::CurvePoint`, `KindFile::CurvePoint` (pm-features, pm-naming, pm-api).
- `State::curve_point(curve, index) -> Vec3`.

Tolerances: joints are classified by `joint_with` with the tolerance of the joint. For pieces the feature made itself, that is the linear resolution. For pieces taken from Edges, it is the sum of the tolerances of the two ends (the rule of `BoundaryCurve::chains`). For pieces that end at a group of an arrangement, it is the tolerance of the group. `Within` belongs to `Tangent`: within the tolerance the tangents cannot be told apart.

## Contracts

Common errors (a new group `FeatureError::Curve(CurveFailure)`, beside `FeatureError::Subd`, codes `Curve.<Variant>`): one group for the failures the curve features share, as `Subd` is one for the tools of a cage. The three errors of the Helix stay where they are (`ParameterError::HelixSize`, `HelixTaper`, `HelixRadius`): they are ranges of its parameters.

- `Curve.TurnsBack { at: Vec3 }` — a joint of the curve turns back on itself.
- `Curve.NotAChain { curves }`, `Curve.NotOneChain { chains }` — the curves a curve feature takes branch, or make none or several chains.

Each feature adds its own variants to `CurveFailure` (see its document). Errors of references are the common `Reference` errors.

`CurveEntry::new(name, chain, pieces, tolerances, on)`: preconditions the invariant of `CurveChain`, no reversed piece and no sliver, one name per piece and one tolerance per point (a violation is a bug, `assert!`); it decides the joints itself, so a `Reversal` is its error, `Curve.TurnsBack` with the point, which the feature returns.

## Costs

A curve of n pieces holds n curves (a NURBS or a Curve on a Surface shared by `Arc`, a line, circle or ellipse inline), 2n + 1 names (each a shared node of about 16 bytes) and, for a piece on a Face, a shared Surface and a curve in its parameter plane. A realistic part has a few curve features of a few to some tens of pieces each, which is negligible next to the World. `State::locate` for a `CurvePoint` is O(curves · points) name comparisons. A consumer taking the chain costs what it costs for a chain of Edges; the sweep adds one fit per piece that is a Curve on a Surface.

## UI

- **Registry.** Each curve feature is a feature module (`helix-feature.tsx` is the pattern): `project-curve-feature.tsx` and `edit-curve-feature.tsx` in `app/packages/ui/src/features`, registered in the registry. The frame knows none of them.
- **Hide and show.** One pair of commands per kind of object, as sketches, planes and points have (`command.hideSketch`, `command.hidePlane`, `command.hidePoint`): `command.hideHelix` and `command.showHelix` become `command.hideCurve` and `command.showCurve`, with the tips `tip.hideCurve` and `tip.showCurve`, for every curve feature.
- **Selection.** The viewer's `ModelPickKind` `'curve'` picks a whole curve. A new `'curvePoint'` picks its points, drawn as markers where a field takes points.
- **Hints.** The hints of fields that now take curves mention them, e.g. `sweep.pathHint`.
- **The UI computes no geometry:** polylines, points, frames, control points and deviations come from the kernel.

## As built

What the code does where it differs from the text above, and why:

- **`CurveEntry::new`** takes the tolerance of every point and returns `Result`: the kind of a joint needs the tolerance of the place where the pieces meet (a group of an arrangement has its own), and only `new` classifies the joints, so it reports the `Reversal` (`Curve.TurnsBack`) instead of asserting that the caller found none.
- **`PieceOnFace`** carries the name of the Face beside its Surface and parameter curve: the names of the pieces are made from what they lie on, and Convert into a Surface Sketch matches the Face by its name as well as its Surface.
- **`BoundaryCurve::plane_of(curves, planes)`** is the rule of the planar surface made callable for both features, an associated function of `BoundaryCurve` in pm-operations.
- **`CurveDisplay::points`** is `Vec<PointDisplay>`, the type the construction points already have, not tuples.
- **Hide and show** are one pair of commands, `hideCurve` and `showCurve`, which the helix module holds for every kind of curve feature (`CURVE_KINDS` in `hiding.ts`), as the sketch module holds those of every kind of sketch.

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
| `plane` with `mode: "normal"`, `path: id` of a curve feature, `atEnd` (default false) | `PlaneDefinition::NormalToCurve { curve: Curve(id), point: CurvePoint(Start or End) }` | `CurvePoint`; NormalToCurve taking `Curve`; the plane translator to handle mode `normal`. The old curve need not run the way the new one runs (the old direction followed the order of the pieces as the old chaining found them): the translator takes the end of the translated curve at which the old plane lay, by the origin of its located frame (`located.after.plane`), with `coincides` within the sum of the tolerance of the point and the linear resolution; an old plane at neither end fails the translation. The sketch on the plane is carried in space from its old frame, as every translated sketch is, so the in-plane axes of the new plane do not matter. |
| `plane` with `mode: "normal"`, `path: id` of a sketch or a 3D sketch (10 files) | `NormalToCurve` with the entity of the sketch and its point at that end | no change of the kernel; the plane translator |
| `surfaceExtrude` with `curves: [{"kind": "curve"}]` (3 files) | Extrude of a profile of curves in space | the change to Extrude ([surface-features.md](surface-features.md#extrude-a-profile-of-curves-in-space)) |
| `helix` | Helix | the Helix translator (missing today) |
| `sketch3d` entity `ref` to a curve feature | — | none in the corpus; a 3D sketch's reference to the model is unsupported today |
| `split line` with a curve, `fill` and `loft` guides of kind curve | — | none in the corpus |

The old `st.curves` also held reference axes (`is_axis`). They are not curve features and are not part of this translation.

`name`, `num`, `visible` and `userHidden` of an old curve feature are not geometry: the feature is hidden where the old one was invisible.

What the translator needs from the `located` block, for every old curve feature: the curve as the earlier application built it, as `located.curve = { points, closed, length }` (points along it: its ends and points between them on every span of the old NURBS), so that the part test compares the translated curve with it. Today the old curve features have no `located` block at all; the exporter of the earlier application must add it (see each feature for its fields).

## Tests

Unit tests:

- `CurveEntry::new`: the names of the points of an open chain of 3 pieces, of a closed chain of 3 pieces, of a closed chain of 1 piece; a `Reversal` and a sliver piece are refused.
- `State::curve_pieces`: one piece for an Edge and an entity; the pieces of a curve with their names; `State::curve_chain` of two curve features that share an end joins them.
- `State::curve_chains`: its two failures reach the tools of a cage as `Subd.NotAChain` and `Subd.NotOneChain` and the curve features as `Curve.NotAChain` and `Curve.NotOneChain`.
- `SketchPath::of_chain`: a closed curve as a closed path; one name and one direction per piece; the case of one piece is `of_curve` (special case against general).
- `Located::CurvePoint`: resolves, names, survives a regeneration with the same sources; is in `State::candidates`.
- The cut of B-spline data, moved: a cubic with a double knot gives two pieces, a quadratic with simple knots gives its Bézier pieces, C2 data give one piece; the STEP tests of `kinks.rs` keep passing.
- Consumers: a sweep along a curve of two straight pieces with a corner (mitre); a sweep along a piece that is a Curve on a Surface (a line projected onto a cylinder across its axis) against the sweep along the fit of that piece given as a spline (the same Faces within the accuracy of the fit); a plane normal to a curve at Start, at End and at a `Corner` joint (`PlaneUndetermined`); Convert of a curve of three pieces gives three sketch curves sharing two points; Convert of a piece on the Faces of a Surface Sketch into that sketch.

Part tests: those of [project-curve.md](project-curve.md) and [edit-curve.md](edit-curve.md); the existing Helix part tests stay unchanged.

## Open points

None. Decided at the sign-off:

- **Extrude of curves in space is built, as a change of Extrude.** 3 old files extrude an Edit Curve into a sheet (`surfaceExtrude` with `curves` and no direction: `fill-fillet-gap-195123`, `fill-ripples-on-strip-202022`, `knit-solid-over-a-sliver-below-a-micron`); the old feature also took Edges and curves of a 3D sketch, and a chosen direction. The kernel has the parts: Sweep and Loft take chains of Edges as a surface profile (`ProfileResult::section_kinds`, `OperationsWorld::edge_profile`), `OperationsWorld::extrude_curves` extrudes a profile of curves, Extrude has a chosen direction ([extrude-start-draft.md](extrude-start-draft.md)), and `ParameterError::ProfileInNoPlane` exists. The rule that joins them: a surface Extrude takes the profile a surface Sweep takes, plus `Curve`; its direction is the chosen one, else the normal of the plane its curves lie in (the plane rule of the planar surface, step 1 of `planar.rs`); curves in no plane without a direction fail with `ProfileInNoPlane`; the ends are lengths, as for every surface. Its table of cases is written as a section of [surface-features.md](surface-features.md) before its code, because it is a change to Extrude and not to the curve features; the plan lists it ([fwpart-compatibility.md](fwpart-compatibility.md)).
