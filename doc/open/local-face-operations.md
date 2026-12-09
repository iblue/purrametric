# Local face operations

Status: draft, not signed off.

This document specifies the principle that the features Draft ([draft.md](draft.md)), Move Face ([move-face.md](move-face.md)) and Dome ([dome.md](dome.md)) share, and what it changes in the skin of `pm-operations`, which Hollow, Offset Surface, Thicken and Delete and Patch already build on ([hollow.md](../hollow.md), [delete-and-patch.md](../delete-and-patch.md), the bottom-up construction). How the code is documented is in [writing-docs.md](../writing-docs.md).

## Goal

The earlier application has three features that change some Faces of a solid and leave the rest: `draft`, `moveFace` and `dome`. None of the three gets a principle of its own: each is a map of the Faces of a solid onto new Surfaces, and the result is the regularized image of the boundary, the rule of the offset of a solid ([hollow.md](../hollow.md), Principle). This document states that rule once, in the form all three use; the feature documents state only their map, their parameters and their cases.

## Principle

**Rule: a local operation gives every Face of a solid an image Surface. The raw image R of the boundary is every Face on its image Surface, every Edge where the images of its Faces meet, every Vertex where its Edges meet. The result is the set of points that R winds around at least once (winding number w ≥ 1).**

This is the rule of the offset of a solid with a map per Face instead of a distance per Face. The changes of topology (an Edge that becomes a step, a Vertex that splits, a Face that vanishes, a wall that runs into a boss) follow from it as in [hollow.md](../hollow.md), without a rule of their own. The maps of the features, and for comparison those of the operations that already build on it:

| Operation | Map of a chosen Face | Map of every other Face |
|---|---|---|
| Move Face (Offset) | its offset by the distance d along its normal | the identity |
| Draft | every ruling through the neutral curve turned about its foot to the draft angle against the pull ([draft.md](draft.md)) | the identity |
| Dome | onto the dome Surface, the identity on the boundary of the Face ([dome.md](dome.md)) | the identity |
| Hollow | an opened Face: the offset by 0 | the offset by ∓t |
| Delete and Patch | a deleted Face: none, it is a gap | the identity |

### The image of a Face

**Rule: the image of a Face is the offset by a distance d of a base Surface S′ whose parameters are those of the old Surface S up to a fixed shift s: the image of the point S(u, v) is S′((u, v) + s) + d · n′((u, v) + s).**

| Map | Base Surface S′ | Shift s | Distance d |
|---|---|---|---|
| the identity | S | 0 | 0 |
| offset (Move Face, Hollow, Offset Surface, Thicken) | S | 0 | d |
| draft | the drafted Surface of the Face ([draft.md](draft.md)) | the parameter of the ruling at the neutral curve | 0 |
| rigid motion (Move Face Translate and Rotate, not built) | S moved | 0 | 0 |

With this the skin needs nothing new to find its points: every point it searches is a point at given distances from given Surfaces (`AtDistance`, `MeetingPoint::at_distances` in `pm-geometric-algorithms`), and for a drafted Face the distance from the drafted Surface is 0. Every image Edge keeps the PCurve of the old Edge, shifted by s.

The Dome is not in this table: its map is the identity on the boundary of the Face, but in its interior it is no shift of parameters. It needs none, because its result follows from additivity without building R (see Regularization).

### Edges from the images of their points

**Rule: an Edge between two Faces is decided by the images of its points under the maps of its two Faces, compared at `EDGE_PLACES` places along it, ends included.**

| Images of its points | Normals of the image Surfaces at the images | Edge in R |
|---|---|---|
| agree | – | its image, the same on both image Surfaces |
| differ | agree, same direction | a step: an image on each image Surface and the step Face between them on the ruled Surface along the common normal |
| differ | differ | sharp: the branch of the intersection of the two image Surfaces through the points beside the old Edge ([hollow.md](../hollow.md#edges-from-their-neighborhood)), with the rule for a tangent end ([hollow.md](../hollow.md#edges-with-a-tangent-end)) |

An Edge of a sheet with one Face is its image (sheets are a stage not built, see the open points).

This rule replaces the one the skin decides by today (the Faces meet smoothly, and they move by the same number), and it gives the same for every offset, because for S′ = S and s = 0 the images of a point P are P + d_a · n_a and P + d_b · n_b:

| Edge in an offset | Images | Normals | Today | The rule |
|---|---|---|---|---|
| tangent, the same distance | agree: \|n_a − n_b\| · d within the resolution | – | image | image |
| both Faces at distance 0 | agree: both are P | – | image | image |
| tangent, different distances | differ by \|d_a − d_b\| | agree | step | step |
| sharp, not both at distance 0 | differ | differ | sharp | sharp |
| tangent, distances that differ by no more than the linear resolution | agree | – | step (the numbers differ) | image: a step lower than the resolution is no Face |

The last row is the only difference, and there the rule is right.

The rows a draft and a move produce, by the same rule:

| Edge | Images | Normals | Result |
|---|---|---|---|
| between a drafted Face and an undrafted one, on the neutral plane (the parting Edge) | agree: the foot of a ruling stays | – | image: the Edge stays |
| between a drafted Face and an undrafted one, off the neutral plane (the top of a drafted wall) | differ | differ | sharp: the drafted Surface cut with the top |
| between two drafted Faces at a corner of a drafted loop | differ | differ | sharp: the two drafted Surfaces cut |
| between two drafted Faces tangent along a ruling (a plane tangent to a cylinder) | agree: both rulings turn in the same plane, perpendicular to both neutral curves, by the same angle | – | image: the turned ruling, still tangent |
| between a drafted Face and an undrafted Face tangent to it | differ off the neutral plane | differ | sharp, with a tangent end on the neutral plane; where the two part, the skin fails ([draft.md](draft.md), open points) |
| between a moved Face and a neighbour at an angle | differ | differ | sharp: the neighbour grows or is cut back to the offset |
| between two moved Faces tangent to each other | agree | – | image |
| between a moved Face and an unmoved Face tangent to it | differ | agree | step |
| between two Faces that are not chosen | agree | – | image: the Edge stays |

### Vertices from the images

**Rule: a Vertex whose images under the maps of all its Faces agree is its image; otherwise it is the point the corners of its Faces end at, each a point at the given distances from the base Surfaces of its Faces.** The rows for steps, for Vertices that split and for Faces that vanish are those of the skin, unchanged ([hollow.md](../hollow.md#vertices-that-split), [hollow.md](../hollow.md#faces-that-vanish)).

### Regularization

As in [hollow.md](../hollow.md) (Computation: the winding number is additive), only valid solids are built:

1. Where R keeps the topology of the solid and runs into nothing, R bounds the result.
2. Where it runs into itself at a feature at inner Loops or at a cavity, the solid B is decomposed into B₀ ∓ M; every piece gets the same maps, a cap like the Face of its foot, and the results are combined by the Boolean (`solid_offset`).
3. Everything else fails with the error of the skin.

The Dome is case 2 with nothing to decompose. With F the domed Face, D the dome and T the solid between them, R = ∂B − F + D = ∂B ± ∂T, so w_R = w_B ± w_T: the result is B ∪ T where the dome lies on the side F faces, B − T where it lies in the material. This holds exactly, whatever T meets, so the Dome is built as that Boolean, which is not a special case but the computation of the rule.

### One plan, then one new Body

Every Body with a chosen Face is planned before the World changes, built new beside the old one, checked for Faces that cut each other, and only then replaces the old one under its name, as in Delete and Patch ([delete-and-patch.md](../delete-and-patch.md), section 3). If anything fails, the World is as it was. Bodies without a chosen Face are not touched.

**Names.** Every Face keeps its name: a moved, drafted or domed Face is the same Face on a new Surface. A step Face is named `Side(Edge)` after the Edge it stands on, as in Offset Surface and Hollow. New Edges and Vertices are named by the namer at the end of the feature, from the Faces they lie between. Thus the Edges between Faces that keep their names keep theirs too, and references of later features survive the feature and its suppression.

**Scope.** The chosen Faces are Faces of solids. A Face of a sheet fails with `Parameter.NotSolid`; local operations on sheets are a stage of their own (open points).

## Algorithm

### Reused

- `pm-operations`, module `skin`: the plan in the order of the dimension (`planned`), the points beside sharp Edges (`beside`), the corner points (`corner_point`), steps (`ruled`, `step_vertex_plan`), Vertices that split (`split`) and Faces that vanish (`gap`).
- `pm-operations`, module `solid_offset`: the decomposition at shells and at features at inner Loops, the caps and the Boolean that combines the pieces.
- `pm-geometric-algorithms`: `AtDistance`, `MeetingPoint::at_distances`, `LiftedCurve`.
- `pm-face-algorithms`: `crossing_faces` for the check of the new Body.
- `pm-operations`: `boolean` (Dome).
- `pm-geometry`: `Surface::straight_beyond`, which runs a Surface on straight beside its Face, so that images of Faces tangent where they meet part beyond.

### New or changed

1. **`FaceImage`** (`pm-operations`, module `skin`, public): the base Surface (none: the old one), the shift s and the distance d of one Face. Constructors `FaceImage::offset(d)` and `FaceImage::onto(surface, shift)`. Invariant: the base Surface is regular over the box the Face needs, shifted by s; established by the plan, which fails with `SkinError::SurfaceEnds` otherwise.
2. **`OperationsWorld::offset_solid`** takes `image: impl Fn(FaceId) -> FaceImage` in place of `distance: impl Fn(FaceId) -> f64`. Every caller (Hollow) passes `FaceImage::offset`; there is no second function. `OperationsWorld::offset_faces` takes the same for sheets.
3. **`Moving`** (module `skin`) is built from a `FaceImage`: the base Surface run on straight beyond the box of the Face shifted by s, the distance, the signed distance and the box.
4. **`edge_kind`** decides by the rule above (images and normals at `EDGE_PLACES`), in place of `meets_smoothly` and `same_distance`; the image of a Vertex likewise. `lever` becomes the larger of the distances the two maps move the point, which for an offset is the larger of the two distances, as today.
5. **The smooth closure of Faces** moves from `pm-features` (`SurfacePlacement::smooth_neighbours`) to `pm-face-algorithms`, as a method of the Body (`FaceAlgorithmsBodyRef::smooth_closure(faces)`: the Faces joined to `faces` through chains of Edges along which their Faces meet smoothly, by `OrientedLaneRef::meets_smoothly`). `SurfacePlacement`, the view `smooth_neighbours_view` of `pm-api` and Draft call it.

### Tolerances

| Decision | Kind of quantity | Function and tolerance | `Within` |
|---|---|---|---|
| the images of a point agree | lengths, two computed points | `p_a.coincides(p_b, LINEAR_RESOLUTION)` | agree: one point within the resolution |
| the normals at the images agree (step or sharp) | directions, with the lever of how far the maps move the point | `n_a.is_same_direction_within(n_b, lever, LINEAR_RESOLUTION)` | – (a yes or no of the helper) |
| the base Surface is regular over the box | length: the distance of the box from where the Surface folds or ends, along its normal or ruling | `classify(distance, LINEAR_RESOLUTION)` | not regular: `SurfaceEnds`, no Surface is proven there |

The tolerances of the points, branches and corners are those of the skin, unchanged.

## Contracts

The operation fails with the errors of the skin and of the offset of a solid, unchanged: `SkinError` (`SurfaceEnds`, `Collapses`, `Steps`, `Crosses`, `VertexSplits`, `LoopsPass`, `EdgeLost`, `Unclosed`) and `SolidOffsetError::Boolean`. The features report them as `OperationFailure { operation: OperationKind::OffsetSolid, error: OperationError::Skin(…) | OperationError::Boolean(…), objects, position }`, with the IDs translated into names, as Hollow does; their codes are `Operation.Offset.*` and `Operation.Boolean.*`. The World is unchanged after a failure.

## Costs

For a solid of F Faces and E Edges:

- **Faces and Edges away from the chosen ones:** both maps are the identity, the images agree at `EDGE_PLACES` evaluations per Edge, and nothing is searched: O(F + E) evaluations, no allocation per object beyond the plan entry.
- **Chosen Faces:** per sharp Edge `EDGE_PLACES` point problems and a trace of the branch, per Vertex at them a corner point (three distances, Newton), per step a ruled Face. O(Edges of the chosen Faces) searches.
- **New Body:** O(F + E) objects, and its check for Faces that cut each other: O(F²) box tests and an intersection per pair of Faces apart whose boxes meet. This dominates a draft of few Faces on a large part, as it does in Delete and Patch.
- **Decomposed:** per feature at inner Loops a copy of the piece, its plan and a Boolean.
- **Memory:** one `FaceImage` per Face: an analytic Surface by value (at most about a hundred bytes) or an `Arc` to a procedural one, a shift and a distance.

A realistic part of the library (2000 Faces, a draft of 40 walls with 4 sharp Edges each) costs 2000 identity Faces at a few evaluations each and 160 traces, then the check of the new Body.

## Tests

- **Unit tests of the rule** (`pm-operations`, module `skin`): every row of the table of Edges, with an offset and with a replaced Surface; the step row with distances 1 and 1 + half the linear resolution, which is an image (against the general case: the same Body as with distance 1 on both).
- **The rule replaces the old one:** every existing test of the skin, of Offset Surface, Thicken, Hollow and Delete and Patch builds the same shapes, and every part test of the folders `hollow`, `offset`, `thicken`, `delete` and `delete-face` keeps its snapshot.
- **Smooth closure:** a block with a rounded vertical Edge: from one side face the closure is the side, the round and the other side; a sharp Edge stops it; the result of `SurfacePlacement::smooth_neighbours` is unchanged.

## Open points

1. **Edges that collapse without a Face that vanishes** (`SkinError::Collapses`): open in the skin ([hollow.md](../hollow.md), open points 1 and 2). A draft that runs a neighbouring Face out partly (the old `draft-consumes-neighbour` cases seq-110, seq-42, seq-269) and a move that runs a narrow Face out need it. Recommendation: no rule in the features; they fail cleanly with the Edge until the skin builds it, for all its users at once.
2. **Sheets.** The skin builds sheets (`offset_faces`); Draft and Move Face on Faces of sheets follow with `FaceImage` unchanged. Recommendation: a stage after the solids, when a part of the library needs it; until then `Parameter.NotSolid`.
3. **Move Face Translate and Rotate** are the rigid motion row of the table of images and need no new machinery. Recommendation: a stage of Move Face ([move-face.md](move-face.md)).
4. **The texts of `Operation.Offset.*`** speak of an offset distance ("the distance is too large for the faces"), which a draft does not have. Recommendation: rewrite them so that they hold for every local operation ("the faces moved this far no longer meet"), rather than texts per feature for one code.
5. **The name of `offset_solid`.** It now offsets a base Surface that may be another one than the Face's. Recommendation: keep the name and `OperationKind::OffsetSolid`, because every image is an offset of a base Surface; rename only if a map appears that is not.

## Links to add

- [hollow.md](../hollow.md), "The raw offset, object by object": a sentence that the Edge and Vertex tables are the case S′ = S of the rule in this document.
- The bottom-up construction: the decision of an Edge by the images of its points.
- [delete-and-patch.md](../delete-and-patch.md), "Changes to the skin": a link here for the generalized decision.
- [extrude-start-draft.md](../extrude-start-draft.md), open point "Draft over ellipses and splines": a link to [draft.md](draft.md) (the drafted Surface).
- [offset-surface.md](../offset-surface.md): the drafted Surface is a procedural Surface with the same contract.
- [pattern.md](../pattern.md), section 17: rows for Draft, Move Face and Dome ([draft.md](draft.md), open points).
- `README.md`: the four documents in the list of documents.
