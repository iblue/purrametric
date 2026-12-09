# Freeform

Status: draft, not signed off.

This document specifies the feature **Freeform**: the Surfaces of chosen Faces are rebuilt as B-spline nets of a degree and a number of spans the user chooses, and the user moves control points of the net while every Edge of the Face that is held keeps its continuity to the Face beside it. The topology of the Body does not change: every Face, Edge and Vertex keeps its name, only geometry and tolerances change. The same feature without moved control points is the command **Rebuild Face**. It replaces the feature `freeform` of the earlier application, whose files must open with it (section [Translation of old files](#translation-of-old-files)). How the code is documented is in [writing-docs.md](../writing-docs.md).

## Goal

Two commands in the tab "Surfaces", one feature:

- **Rebuild Face:** pick Faces of solids or sheets; each gets a Surface that is a non-rational B-spline net of degree p_u × p_v and n_u × n_v spans (or as many spans as a tolerance needs), as near to the Face as the net allows, meeting the Faces beside it along every held Edge with the continuity set per Edge (G0 to G3). Typical uses: a Face of many patches or a high degree (a fill, a loft through many sections, an imported spline) made light and fair; a Face brought to a degree a downstream system needs; a Face made editable by control points.
- **Freeform:** the same on one Face, and then the user picks control points of its net and drags them, in the world, along the Face (u, v, normal) or in a plane, with a falloff to the points around and mirrored about a plane. Where a move would break a held Edge, the moved points that the Edge holds stay; the rest moves exactly as dragged.

The result is the same Body with the same names. Edits survive regeneration: after an upstream change the Face is rebuilt and the edits are applied again at the same places of the Face, in the same frames (a push of 2 mm along the normal stays a push of 2 mm along the normal of the changed Face).

What is not part of it: several Faces merged into one Surface (that is a fill over the boundary of their union, see [meownurbs.md](../meownurbs.md) and [delete-and-patch.md](../delete-and-patch.md), open point 6); a control cage (that is SubD, see [subd.md](../subd.md)); new Edges or Faces of any kind.

## Principle

### 1. One rule: the nearest net that keeps the held Edges

**Rule: each chosen Face gets the Surface S, among the B-spline nets of its space (degree, spans and square map, section 3), that first meets the conditions of its held Edges, in the order of their importance (position, then tangent, curvature, rate of curvature), and then lies nearest to the Face moved by its edits. The moves the user enters are moves of control points; where a move would break a held condition, the least change of the moved control points that keeps it is taken.**

Written out with the base net B (the net that meets the conditions and lies nearest to the Face without edits, the "rebuild"), the displacement D of the control points that the edits add up to (section 4), and V the linear space of displacements whose value and cross derivatives up to the order of each held Edge vanish along it:

S = B + Π_V(D)

Π_V is the orthogonal projection onto V in the space of control points (the sum of the squared displacements of the control points is the measure of change). Its consequences, which are not rules of their own:

- A displacement that keeps every held Edge (D in V) is taken exactly: a control point dragged by 2 mm moves by 2 mm.
- Where a held Edge runs along a line of the grid (a side of the net, section 3), V is exactly the space in which the first k + 1 rows of control points at that side stay where they are (k the order of the Edge): the value and the first k derivatives across a side of a clamped net depend on those rows only. The moves of these "bound" points are dropped, nothing else changes. This is the behaviour of the earlier implementation.
- Where a held Edge runs oblique to the grid (a trimmed Face), the moves near it are reduced by the least change that keeps the Edge, and the share of each edit that is kept is reported.
- V holds the continuity of B exactly, which is stricter than geometric continuity: a move of the row next to a side within the tangent plane of the Face beside would keep G1 too, and is not offered. The stricter space is linear, the same for the three coordinates, keeps every order of B at once, and costs freedom only in the k + 1 rows next to a held side.

The rule is the same for one Face and for several, for solids and sheets, for Faces with and without holes. Faces are rebuilt independently of each other (section 2 makes the targets of an Edge between two rebuilt Faces the same for both), so the result does not depend on the order of the Faces in the list.

### 2. The targets of a held Edge

**Rule: an Edge is held to what is on its other side in the result. For an Edge between a rebuilt Face and a Face that stays, that is the Face that stays. For an Edge between two rebuilt Faces it is the mean of the two input Faces, the same target for both, so that the two results meet each other. For an open Edge (one Face) it is the input Face itself.**

The condition of order k at a sample of the Edge, with d the direction across the Edge in the parameter plane of the net, follows section 2 of [meownurbs.md](../meownurbs.md) (one implementation for both features, see section 8):

| Order | Condition | Target |
|---|---|---|
| G0 | S = C(t), the curve of the Edge | the curve of the Edge, which stays (section 6) |
| G1 | S_d · n = 0, n the normal of the other side | S_d of the pass before, turned about the tangent of the Edge into the tangent plane of the other side, keeping its length |
| G2 | S_dd · n = II(S_d, S_d) of the other side | S_dd of the pass before, its normal part set to the normal curvature of the other side along S_d |
| G3 | the third-order term of the other side along S_d | S_ddd of the pass before, its normal part set to that term |

The mean of two input Faces at an Edge between two rebuilt Faces is taken per order: the normal is the normalized sum of the two oriented normals (both Faces belong to one Body and are oriented alike, so the sum is the common normal where they are tangent and the bisecting normal where they are not); the normal curvature across the Edge and its rate along the direction across are the means of the two Faces' values in the common normal. Where the sum of the two normals vanishes (the two Faces fold back onto each other along the Edge) there is no common tangent plane. The decision is `classify(|n_A + n_B| · lever, tol)` at every sample, with the lever the diagonal of the box of the two Faces and tol the tolerance of the Edge (an angle times a lever, as every decision on directions): `Greater` gives the common normal; `Within` fails with `NoCommonTangentPlane { edge }` if G1 or more is asked (G0 needs no normal); `Less` cannot occur for a length and is a bug.

The side of a G1 target is given by the orientation of the Lane of the rebuilt Face, as in meowNURBS: the Face continues on its own side of the Edge. It is never a comparison of measured directions.

**Default per Edge:** an open Edge is `Free` (no condition: it moves with the new Surface, section 6). A shared Edge is G1 where its Faces join smoothly by the tangency rule of the kernel (`FaceAlgorithmsEdgeRef::joins_smoothly_along`, the rule the `smooth` flag of an Edge records), G0 where they do not. The user sets any Edge to G0 to G3, and an open Edge also to `Free`; `Free` on a shared Edge fails with `FreeOnSharedEdge { edge }` (an Edge of two Faces cannot follow one of them).

**Vertices.** Where two held Edges of a Face meet at a Vertex, their conditions must be compatible there. The rule is the one of section 3 of [meownurbs.md](../meownurbs.md), shared: the lowest order at which they are not compatible gives way at that Vertex over a relief; position never gives way.

### 3. The square map: where the net lies on the Face

The net has a domain, the square [0, 1]² extended by `extend` on every side, and the **square map** Q maps the square into the parameter plane of the input Surface of the Face. The base fit samples the input Surface at Q(s, t); the edits live in the coordinates (s, t) (section 4). The name "square map" avoids a clash with the existing `Chart` of `pm-geometry`, a different concept (a separable map of a parameter plane for triangulation).

**Rule: the sides of the net lie on the sides of the Face where the Face has four (the held Edges then run along lines of the grid); otherwise the net covers the region of the Face in its parameter plane and the Face stays trimmed by its Edges.**

- **Sides map:** the Face has four sides by the rule of SubD From Faces (`face_sides`: one Loop cut at its four corners, a corner a Vertex whose joint is not tangent), and `shrink` is on. Q is the Coons map of the four sides in the parameter plane (the linear blends of opposite sides minus the bilinear blend of the corners), the formula of From Faces (one implementation, section 8). Each side is parametrized by the parameters of its Lanes' PCurves, each Lane affinely onto its share of [0, 1], the shares in proportion to the lengths of the Edges; so every side's PCurve in the new parameter plane is a segment of a line of the grid, exactly, at the same parameter as its Edge. The first direction of the net runs along the side that contains the `direction` Edge, in the sense of that Edge's curve, from the start of that side; the second from that side to the opposite one. Outside [0, 1]² (with `extend` > 0) each side's PCurve is continued along the line of its end tangent, and the Coons formula is evaluated with the continued sides.
- **Box map:** every other Face, and every Face with `shrink` off. Q is affine: the smallest rectangle containing the region of the Face (the boxes of its Lanes' PCurves) in an orientation, with `shrink` on; the domain of the Surface with `shrink` off, in each direction where the domain is bounded (the box of the Face where it is not). The orientation is the chord of the `direction` Edge's PCurve, or the u axis of the parameter plane without a `direction`. The PCurves of the Face are carried into the new parameter plane by the inverse of Q, exactly (an affine map of every kind of PCurve is exact; a circle becomes an ellipse).
- **Tube map** (open point 4): two ring Loops on a periodic Surface (the side of a hole, a zone of a sphere); `face_sides` gives ring, seam, ring, seam. Q is the sides map with the net periodic around (the knots of `KnotVector::new(.., periodic: true)`); the rings are the held sides.

The square map exists only where the input Surface is defined and regular over the whole domain of the net. A pole within it (the apex of a cone, a pole of a sphere) fails with `NoChart { face, reason: Pole }`; a region that winds around a periodic Surface without being a tube fails with `NoChart { face, reason: Wraps }`; a domain beyond the regular range of the Surface (its extension by the rule of [nurbs-extension.md](../nurbs-extension.md)) fails with `NoChart { face, reason: OutsideSurface }`.

**Default direction.** Without a `direction` Edge, the sides map takes as its first direction the pair of opposite sides along which the parameter u of the input Surface changes more (the absolute change of u between the corners of each pair, compared with `compare_with_tolerance` at the parameter resolution of the Surface). `Within` means both pairs serve equally: if the degree and the spans are the same in both directions, either gives the same Surface up to the order of its parameters, and the pair with the first Lane of the Loop is taken; if they differ, the feature fails with `DirectionAmbiguous { face }`. As soon as an edit is made, the UI writes the `direction` that was used into the feature (the kernel reports it), so that the frame of the edits never depends on this decision again.

### 4. Edits: displacement fields in the square of the Face

**Rule: an edit is a displacement field over the square of the Face, a B-spline in its own space: the degree, the spans and the extension of the net it was made on. It is attached to the square, not to the net that happens to be current: when the current net differs, the field is expressed in the current net, exactly where the spaces nest, in least squares where they do not.**

An entry of `edits` holds:

| Part | Meaning |
|---|---|
| space | degree [p_u, p_v], spans [n_u, n_v], extension e of the net the entry was made on; its control points are the nodes (i, j), 0 ≤ i ≤ n_u + p_u − 1, likewise j |
| points | the nodes (i, j) the user picked, in that space |
| frame | `World`, `Surface` or `Plane(plane)`: the axes in which the offset is given |
| offset | (dx, dy, dz) in mm |
| radius | the falloff in nodes (≥ 0): nodes within index distance r of a picked node move by (1 − (d / (r + 1))²)² of the offset, d the Euclidean distance in (i, j) to the nearest picked node; 0 = the picked nodes only |
| symmetric | optional plane: the entry is mirrored about it (below) |
| enabled | a disabled entry is kept and ignored |

The displacement of a node is its weight times the offset in the frame of that node: `World` the axes of the world; `Plane` the x axis, the y axis and the normal of the plane; `Surface` the unit u direction, v = n × u and the outward normal n of the base net B at the node's Greville place, the normal oriented by the Face. The frames are taken from B of the current regeneration, so a push along the normal follows the Face when an upstream feature changes it.

The field of the entry is the B-spline of its space with these displacements as control points. On the current net it is expressed by the exact refinement where the current space contains the entry's (the same knots or more, the same degree or higher: knot insertion and degree elevation per direction, `NurbsSurface::refined`) and by the least squares of the current space against the field at the samples of the base fit otherwise (warning `EditsReplaced { entry }`). When the net is unchanged the refinement is the identity, and the picked control points move exactly by the offset. The entries add up: D is their sum, in the order of the list.

**Symmetric.** The plane mirrors the space of the entry onto itself by one of the eight symmetries σ of the square (the identity, the two flips, the two diagonals, the three turns): the one under which the mirror image of every node of B (evaluated at the Greville places of the entry's space) is nearest to the node σ maps it to. If for some node the nearest is a different node, or two nodes are equally near (`compare_with_tolerance` of the distances at the linear resolution gives `Within`), the Face is not symmetric to the plane in this net and the feature fails with `NotSymmetric { entry }`. The entry then moves the nodes σ(i, j) by the mirrored displacements R·δ (R the reflection); a node that σ keeps moves by the symmetric part (δ + R·δ) / 2, so the result stays symmetric. The rule has no threshold: the nets of a symmetric Face are symmetric up to the accuracy of the fit, far below the spacing of the nodes.

### 5. Edits and held Edges: the least change

Π_V of section 1 is computed per Face, once per regeneration of the net (not per drag, section [Costs](#costs)):

- **Sides of the net** (the held sides of a sides map without extension): V fixes rows 0 to k at each held side; Π_V sets the displacement of those nodes to zero. This is an optimization of the general case below, tested against it.
- **Edges oblique to the grid** (box map, or any map with extension): the conditions "displacement and cross derivatives up to order k vanish" are rows at samples along the Edge, as many per span of the net it crosses as the base fit takes (section [Algorithm](#algorithm)). V is the null space of these rows, taken by a rank-revealing factorization with the pivot rule of `pm-numerics` (`SINGULAR_PIVOT`, relative to the largest pivot); Π_V(D) = D − Z (Zᵀ D) with Z the orthonormal basis of the row space. The same Z serves the three coordinates.

The share of an entry that is kept, |Π_V(D_e)| / |D_e| over its nodes, is reported per entry; it is information, not a decision.

### 6. Sewing back: what changes in the Body

**Rule: the Face keeps its Loops, Lanes, Edges and Vertices. Its Surface is replaced; its PCurves are carried by the square map; held Edges keep their curves and get the tolerance their gap needs; free Edges become curves on the new Surface; every other Face, Edge and Vertex of the Body is untouched except for tolerances of the Vertices of the Face.**

| Object | What happens |
|---|---|
| Face | `FaceMut::set_surface` with the new `NurbsSurface` (built by `NurbsSurface::new`, which refuses a Surface that is not regular: a fold, section 7) |
| Lane of the Face | `LaneMut::set_pcurve` with its PCurve carried by the inverse of Q: a line of the grid on a sides map, the affine image on a box map; same parameter as its Edge in both cases |
| held Edge | keeps its curve and its other Lanes; tolerance (`EdgeMut::set_tol`) = the largest deviation over all its Lanes, measured as the full check measures it (the deviation of `DeepCheckError::EdgeOffTolerance`); it must stay below `MAX_LOCAL_TOL`, otherwise `EdgeOff { edge, gap }`; the `smooth` flag is set by the tangency rule on the result |
| free Edge | its curve becomes the curve of its PCurve on the new Surface (`Curve::Surface`, exact, gap zero); needs a topology setter that replaces the curve of an Edge by another one (missing, see below) |
| Vertex | where a held Edge ends: stays, its tolerance raised to cover the ends of the curves of its Edges and Lanes (`VertexMut::raise_tol`); where only free Edges meet: moves to the point of the new Surface at its corner of Q (setter missing) |

Several rebuilt Faces are replaced together, after all their nets are solved from the same input World.

### 7. What is accepted

**Rule: a result is accepted when every held Edge meets its order within the tolerance of continuity outside the reliefs of section 2, every Edge stays within `MAX_LOCAL_TOL`, the new Surface is regular, and the rebuilt Face crosses no other Face of its Body. Otherwise the feature fails, with the Edge, the entry or the Face where it misses.**

- **Position:** the tolerance of the Edge, section 6.
- **G1 to G3:** measured as Evaluate › Continuity measures them (`pm-analysis`, `continuity`), with the tolerance of continuity of the kernel (open point 2: the kernel has none yet; `ContinuityTolerances` come from the UI). Missed: `ContinuityMissed { edge, order, measured }`.
- **Folds:** `NurbsSurface::new` proves the Surface regular. If the base net B is not, `Folds { face, entry: None }`; if B is and S is not, the entries are added in the order of the list until the sum is not regular, and that entry is named: `Folds { face, entry: Some(k) }`.
- **Crossings:** the rebuilt Face against every other Face of its Body, including the Faces that share an Edge or a Vertex with it, away from what they share: `Crosses { face, other }`. `FaceAlgorithmsBodyRef::crossing_faces` skips the pairs that share an Edge or a Vertex today; it must be extended (section [Algorithm](#algorithm)).
- **Spans by tolerance:** in the mode `Tolerance`, the largest distance of B from the input Face (at the samples of the fit and between them, as the fit of `pm-geometry` measures it) is at most the tolerance; `compare_with_tolerance(deviation, tolerance, LINEAR_RESOLUTION)`: `Less` and `Within` meet it (the request is not resolved finer than the linear resolution), `Greater` asks for more spans. In the mode `Fixed` the deviation is reported, never a failure: the net is what the user asked for.

### 8. Relation to meowNURBS and SubD

Freeform is an operation of its own: it changes the geometry of existing Faces and creates nothing, where meowNURBS creates a new sheet and SubD a new Body from a cage. It shares with them what is the same problem:

| Shared with | What | Where it lives |
|---|---|---|
| meowNURBS | the targets of order 0 to 3 across an Edge (section 2): one function, replacing the version inside the meowNURBS port and the one of the earlier Freeform | `pm-geometry`, a method of `SurfaceDerivatives` (the derivatives of the other side) |
| meowNURBS | the compatibility at Vertices and its reliefs | the meowNURBS solver in `pm-geometric-algorithms`, after its clean-up |
| meowNURBS | the principle "conditions first, then the term": meowNURBS minimizes the energy among the nets that meet the conditions, Freeform the distance to the Face; meowNURBS's guides are already a distance term | one constrained solver of nets, `pm-geometric-algorithms` (open point 1 decides how both meet derivative conditions) |
| meowNURBS | the basis of B-splines and the banded Cholesky | `KnotVector::basis` (`pm-geometry`) and `SymmetricEnvelope` (`pm-numerics`); the port has its own copies (`find_span`, `ders_basis_funs`, `Banded`), which the clean-up removes |
| SubD From Faces | the four sides of a Face (`face_sides`, today private in `pm-features`, its `SidePiece` in `pm-subd`) and the Coons map of four sides (inside `from_faces::grid_of`) | `face_sides` public in `pm-face-algorithms`; `SidePiece` and the Coons map in `pm-geometry` |
| SubD (UI) | the manipulator: arrows along three axes of a frame, dragged in screen space | `app/packages/ui/src/modes/subd/manipulator.ts`, moved to a module shared by the modes |
| SubD Match | nothing: Match sets the first row of a cage only (G0 and G1); Freeform's conditions are those of meowNURBS | |

The dependency is real: Freeform is built after the meowNURBS port is brought to the rules of the kernel (its module is exempt from the lint of floating-point comparisons and duplicates the basis and the banded solve), or together with that clean-up.

## Cases

Every case follows from the rule of section 1 and the rules of sections 2 to 7; the column "Follows from" names which. A special case is an optimization that gives the same within the tolerance and is tested against the general case; none of the rows is a rule of its own.

| # | Case | What happens | Follows from |
|---|---|---|---|
| 1 | one Face, four sides, iso-parametric in its Surface (a round between two planes, a side of an extrusion, a loft between two sections) | sides map, which is affine here; held sides are rows of the net; PCurves lines of the grid | 1, 3 |
| 2 | one Face, four sides, not iso-parametric (a four-sided fill, a Face trimmed to four Edges) | sides map (Coons): the new Face has its sides on the sides of the net; the input was trimmed, the result is not | 3 |
| 3 | a side of several Edges (smooth joints along a side) | one side of the net; each Edge held with its own condition; where the condition changes at a Vertex on the side, the Vertex rule | 2, 3 |
| 4 | three, five or more corners; or `shrink` off | box map, held Edges oblique to the grid, the Face stays trimmed | 3 |
| 5 | a Face with holes | box map (four sides need one Loop); the Edges of the holes held like the others | 3 |
| 6 | two ring Loops (a tube) | tube map, periodic net (open point 4; until then `NoChart { reason: Tube }`, as the earlier implementation refused periodic Faces) | 3 |
| 7 | a pole inside the domain of the net | `NoChart { reason: Pole }` | 3 |
| 8 | a region winding around a periodic Surface, not a tube | `NoChart { reason: Wraps }` | 3 |
| 9 | the net beyond where the input Surface is defined (`extend`, `shrink` off on a bounded Surface) | `NoChart { reason: OutsideSurface }` | 3 |
| 10 | a planar Face | the fit is exact for every degree; the Face lies in the same plane as a NURBS Surface | 1 |
| 11 | a Face of a solid | every Edge shared, no `Free` | 2 |
| 12 | a Face of a sheet, open Edges by default | `Free`: the Edge becomes the curve of its PCurve on the new Surface; Vertices where only free Edges meet move | 2, 6 |
| 13 | an open Edge set to G0 to G3 | held to the input Face itself: G0 keeps the Edge where it is, G1 keeps the tangent plane of the input along it | 2 |
| 14 | `Free` on a shared Edge | `FreeOnSharedEdge { edge }` | 2 |
| 15 | Edge between a rebuilt Face and a Face that stays | target from the Face that stays | 2 |
| 16 | Edge between two rebuilt Faces | the mean target for both; G0 the shared curve; independent of the order of the list | 2 |
| 17 | two rebuilt Faces fold back at their Edge, G1 or more asked | `NoCommonTangentPlane { edge }` | 2 |
| 18 | continuity asked that the input does not have (G1 at a crease) | the target turns the cross derivative into the tangent plane of the other side; the shape changes near the Edge; accepted if measured within the tolerance | 2, 7 |
| 19 | two held Edges incompatible at a Vertex | the meowNURBS Vertex rule: the lowest incompatible order gives way over a relief; position never | 2 |
| 20 | too few rows or too low a degree across for the order asked | the conditions are met as far as the net allows; the acceptance fails with `ContinuityMissed { edge, order, measured }`; the UI names the rows and the degree the order needs (k + 1 rows at each side, degree ≥ k across) as a hint | 7 |
| 21 | several Faces, not adjacent | each Face on its own | 1 |
| 22 | an edit on nodes that no held Edge binds | taken exactly | 1 |
| 23 | an edit on bound rows of a held side | the bound part dropped, the rest exactly; share kept reported | 1, 5 |
| 24 | an edit near an oblique held Edge | least change that keeps the Edge; share kept reported | 1, 5 |
| 25 | a falloff reaching past the net | only the nodes of the net; the weights are not renormalized | 4 |
| 26 | symmetric entry, Face symmetric to the plane | mirrored by σ; nodes on the mirror line take the symmetric part | 4 |
| 27 | symmetric entry, Face not symmetric in this net | `NotSymmetric { entry }` | 4 |
| 28 | entry in the space of the current net | identity: the nodes move by the offset times the falloff | 4 |
| 29 | entry in another space that the current one contains (degree raised, spans multiplied) | refined exactly | 4 |
| 30 | entry in a space the current one does not contain | least squares; warning `EditsReplaced { entry }` | 4 |
| 31 | a node of an entry outside its own space | `ParameterError::EntryPointOutside { entry, point }` | definition |
| 32 | edits that fold the net | `Folds { face, entry }` | 7 |
| 33 | a rebuilt Face that crosses another Face of the Body (also a neighbour away from their Edge) | `Crosses { face, other }` | 7 |
| 34 | edits on several Faces | `ParameterError::EditsNeedOneFace { count }` (open point 7) | definition |
| 35 | `extend` > 0 on a sides map | the sides are inner lines of the grid; held Edges met at samples (the general case of section 5) | 3, 5 |
| 36 | spans by tolerance | the smallest uniform spans per direction that meet it; `ToleranceNotReached { face, deviation }` at `FREEFORM_MAX_SPANS` | 7 |
| 37 | fixed spans | the net as asked; deviation reported | 7 |
| 38 | a held Edge farther than `MAX_LOCAL_TOL` from the new Face | `EdgeOff { edge, gap }`; in the mode `Tolerance` the spans grow first (open point 3) | 6 |
| 39 | `direction` not an Edge of the Face | `DirectionNotOnFace { edge }` | 3 |
| 40 | no `direction`, both pairs of sides equal, degree or spans differ per direction | `DirectionAmbiguous { face }` | 3 |
| 41 | upstream change of the Face's shape | rebuilt; fixed spans keep the net, tolerance re-chooses it; edits applied in the square, frames from the new B | 4 |
| 42 | upstream change of the number of sides (the map changes kind) | edits keep their square coordinates in the new map; warning `EditsReplaced` for each entry | 3, 4 |
| 43 | a chosen Face lost upstream | the reference fails as every reference of the kernel does (`FeatureError` of the resolution) | definition |
| 44 | a condition on an Edge of no chosen Face | ignored, warning `ConditionUnused { edge }` | definition |

## Feature definition

### Parameters

| Parameter | Type and unit | Range | Default | Meaning |
|---|---|---|---|---|
| `faces` | Face references | ≥ 1; exactly 1 if `edits` is not empty | | the Faces rebuilt, each on its own |
| `degree` | [u, v], integers | 1 to `MAX_NURBS_DEGREE` (11) | [5, 5] (`FREEFORM_DEFAULT_DEGREE`) | degree of the net per direction |
| `spans` | `Fixed { u, v }` or `Tolerance { mm }` | spans 1 to `FREEFORM_MAX_SPANS`; tolerance > `LINEAR_RESOLUTION` | `Fixed { 1, 1 }`; the UI offers `FREEFORM_DEFAULT_TOLERANCE` = 0.01 mm when switching | uniform spans of the net, or as many as the tolerance needs |
| `direction` | optional Edge reference | an Edge of the Face | none | the first direction of the net (section 3) |
| `extend` | fraction of the side of the square, per side | ≥ 0 | 0 | the net reaches beyond the Face |
| `shrink` | bool | | on | the net is laid over the Face; off: over the domain of the Surface |
| `edges` | list of (Edge reference, `Free` or G0 to G3) | | empty: the defaults of section 2 | the condition per Edge |
| `edits` | list of entries (section 4) | | empty | the moves of control points |

`FREEFORM_MAX_SPANS` = 50: a net of up to 59 × 59 nodes at degree 9, the size whose base fit and projection stay within the budget of section [Costs](#costs) and at which a user still picks control points by hand; the mode `Tolerance` is bounded by the same number, so every net it chooses is one the user could have chosen. `FREEFORM_DEFAULT_DEGREE` = 5 and `FREEFORM_DEFAULT_TOLERANCE` are the defaults of the earlier application, kept so that its files and habits carry over. All three live in the feature module (`pm-features`), the tolerance as a default of a user parameter, not as a tolerance of the kernel.

The protocol carries the feature as `FeatureSpec::Freeform` with the fields above (Edge and Face references as every feature references them; the frame of an entry `World`, `Surface` or `Plane(plane reference)`; the condition of an Edge `Option<Continuity>` with `None` for `Free`). The part file stores it in the same form (`api`, `file.rs`).

### References and regeneration

- `faces`: `Need::Many` (`Need::One` when `edits` is not empty), resolved with `ctx.resolve_among` as meowNURBS resolves its pieces. A Face that the upstream features split resolves to its pieces; with edits that is a failure of the resolution (the edits belong to one square).
- `direction`, the Edges of `edges`: Edge references; `direction` must be an Edge of the resolved Face (`DirectionNotOnFace`).
- the planes of `frame` and `symmetric`: plane references as Mirror and the sketches use them (base planes, plane features, planar Faces).
- Regeneration rebuilds from the input World of the feature every time; nothing of an earlier result is reused except through the memo of section [Costs](#costs), which never changes a result.

### Names

No object is created; every Face, Edge, Vertex and the Body keep their names, as with Extend Surface. The feature has a token for its kind, `Token::Freeform` (the next free value after `FaceCap`), used for its label and in the trace, not in any name of an object.

### Suppression and rollback

A suppressed Freeform passes its input World on unchanged; later features find the same names on the unchanged Faces. Rollback before it shows the input. A failing Freeform fails its feature like every feature (the boundary at the feature catches errors and bugs), and the later features regenerate from its input.

## Algorithm

### Steps

| Step | What | Where |
|---|---|---|
| F1 | resolve the references; check the ranges of the parameters (`ParameterError`) | `pm-features`, `freeform.rs` |
| F2 | look up the prepared fit in the memo of the feature (key: the input World's version, `World::same_version`, and every parameter except `edits`) | `pm-features` with `pm-cache` `Memo` |
| 1 | per Face: its Edges with their Lanes, each classified open, shared with a Face that stays, shared with another rebuilt Face | `pm-operations`, `freeform.rs` |
| 2 | per Edge its condition: the one of `edges`, else the default (`joins_smoothly_along`) | `pm-operations` |
| 3 | per Face its four sides (`face_sides`) or none, and its square map Q (section 3) | `pm-face-algorithms` (sides), `pm-geometry` (`SquareMap`) |
| 4 | samples of the input Surface over the domain of the net: per span and direction max(`FIT_SAMPLES_PER_SPAN`, degree + 1) places (enough to determine a span and to measure it); samples along each held Edge at the same density per span it crosses, with the derivatives of the other side up to the order asked (analytic, `SurfaceDerivatives`) | `pm-geometric-algorithms` |
| 5 | the base net B: the conditions met order by order with targets from the pass before (section 2), then the least squares to the samples within what the conditions leave free; in the mode `Tolerance`, spans chosen (below) | `pm-geometric-algorithms`, the constrained solver shared with meowNURBS |
| 6 | the projection Π_V (section 5), the frames of B at the Greville places of every space in use | `pm-geometric-algorithms` |
| F3 | store B, Π_V, the frames and the carried PCurves in the memo (this is the "prepared fit") | `pm-features` |
| 7 | D: the fields of the enabled entries expressed in the current net and summed in list order (section 4) | `pm-geometric-algorithms` |
| 8 | S = B + Π_V(D); `NurbsSurface::new` (or `new_from` B when only the control points changed: the proof of regularity is redone for the spans whose control points moved) | `pm-geometry` |
| 9 | the Body changed as section 6 says, all rebuilt Faces together | `pm-operations` with the setters of `pm-topology` |
| 10 | acceptance (section 7): gaps, continuity, folds, crossings | `pm-operations`, `pm-analysis`, `pm-face-algorithms` |
| F4 | warnings, and for a preview the view of the net (section [UI](#ui)) | `pm-features`, `pm-api` |

**Spans by tolerance (step 5).** For each direction the smallest number of uniform spans at which every line of samples in that direction is fitted by the curves of that direction within half the tolerance (the two directions' errors add at most), found by doubling from 1 and then bisecting between the last two counts; then B is fitted with the two counts and measured; while it misses (section 7), the count of the direction whose lines miss more is raised by one, up to `FREEFORM_MAX_SPANS` (`ToleranceNotReached`). The held Edges are part of the measure: a count at which an Edge is off by more than `MAX_LOCAL_TOL` misses. Deterministic: integer counts, comparisons of measured errors with `compare_with_tolerance` at the linear resolution, `Within` meets the request.

**Solving B (step 5).** On a sides map without extension the held conditions fix the rows next to the held sides and the rest is a least-squares problem with a Kronecker structure: the matrix of the samples is the tensor product of the two directions' matrices, restricted to the free rows and columns, so the solve separates into a fit of every line of samples along u, then of every column along v, each with banded normal equations (bandwidth p + 1); the rows of the held sides are solved first, side by side, jointly where two sides share the block of a corner. This is the optimization of the general case and is tested against it. The general case (oblique held Edges) is the constrained least squares: each order's condition rows, then the samples, within the null space of the orders before (open point 1).

**Carrying the PCurves (step 9).** On a sides map every Lane of the Face becomes a segment of a grid line (`PCurve` of a `Line2`), parametrized affinely as section 3 says. On a box map each PCurve is mapped by the inverse of the affine Q. No projection of curves onto the new Surface is needed; the gaps are measured afterwards.

### Functions reused

| Function | Crate | Used for |
|---|---|---|
| `FaceAlgorithmsEdgeRef::joins_smoothly_along` | `pm-face-algorithms` | default conditions, the `smooth` flag of the result |
| `face_sides` (moved, made public) | today `pm-features` (`subd_geometry.rs`) | the four sides |
| `KnotVector::new`, `KnotVector::basis` | `pm-geometry` | uniform clamped (and periodic) knots, the basis with derivatives |
| `Nurbs::refined` | `pm-geometry` | per direction, for `NurbsSurface::refined` |
| `NurbsSurface::new`, `new_from` | `pm-geometry` | the Surface with its proof of regularity |
| `SurfaceDerivatives` | `pm-geometry` | the analytic derivatives of the other side up to order 3 |
| `SymmetricEnvelope::cholesky`, `Cholesky::solve_in_place` | `pm-numerics` | the banded normal equations |
| `FaceMut::set_surface`, `LaneMut::set_pcurve`, `EdgeMut::set_tol`, `EdgeMut::set_smooth`, `VertexMut::raise_tol` | `pm-topology` | sewing back |
| `Curve::Surface(SurfaceCurve)` | `pm-geometry` | the curve of a free Edge |
| the measure of `DeepCheckError::EdgeOffTolerance` | `pm-analysis` (`check.rs`) | the gap of a held Edge, made callable for one Edge |
| the measures of Evaluate › Continuity | `pm-analysis` (`continuity.rs`) | acceptance of G1 to G3 |
| `compare_with_tolerance`, `classify`, `coincides` | `pm-numerics` | every decision on a measured quantity |

### Functions new

| Function | Crate | What |
|---|---|---|
| `SidePiece`, the Coons map of four sides | `pm-geometry` | moved from `pm-subd` (the type) and `from_faces::grid_of` (the formula); From Faces calls it |
| `SquareMap` (`Sides`, `Box`, later `Tube`) with `point(s, t)`, `inverse_pcurve(&PCurve)` | `pm-geometry` | section 3 |
| `NurbsSurface::refined(u_knots, v_knots)` | `pm-geometry` | knot insertion and degree elevation per direction, the tensor product of `Nurbs::refined` |
| `KnotVector::greville(i)` | `pm-geometry` | Greville places (frames, symmetry) |
| `SurfaceDerivatives::matched_cross_derivative(order, own, across, side)` | `pm-geometry` | the target of order 1 to 3 (section 2); replaces the copy in the meowNURBS port |
| the constrained net solver, generalized from meowNURBS (a distance term beside the energy) | `pm-geometric-algorithms` | B (section 1, open point 1) |
| `FreeformFit` (prepared fit: B, Π_V, frames, carried PCurves) and `EditField` (an entry's field, its refinement into a space, its symmetry σ) | `pm-geometric-algorithms` | sections 4 and 5 |
| `face_sides` public, `FaceAlgorithmsFaceRef::sides` | `pm-face-algorithms` | moved from `pm-features` |
| crossings of one Face with the Faces of its Body including neighbours, away from what they share | `pm-face-algorithms`, extending `crossing_faces` | section 7 |
| `EdgeMut::replace_curve` (a different curve, with the caller's duty to give the Lanes their PCurves at the same parameter) and `VertexMut::set_point` | `pm-topology` | free Edges and their Vertices (section 6) |
| `OperationsWorld::freeform(spec) -> Result<FreeformReport, OperationError>` | `pm-operations` | steps 1 to 10 |
| `FreeformError` (as `OperationError::Freeform`) | `pm-operations` | the codes of section [Contracts](#contracts) |
| `Feature::Freeform`, `OperationKind::Freeform`, `Token::Freeform` | `pm-features`, `pm-naming` | the feature |
| `FeatureSpec::Freeform`, `FreeformView` in `ReplyBody::Previewed` | `pm-protocol` | the definition and the view |

### Tolerances by kind

| Quantity | Kind | Tolerance |
|---|---|---|
| gap of a held Edge against `MAX_LOCAL_TOL` | length | `compare_with_tolerance(gap, MAX_LOCAL_TOL, LINEAR_RESOLUTION)`: `Less` holds; `Within` and `Greater` fail with `EdgeOff` (the bound is the precondition of `set_tol`, a value at it is not stored safely) |
| deviation against the user's tolerance | length | `LINEAR_RESOLUTION`; `Within` meets it |
| normals of two rebuilt Faces folding back | direction | angle times the lever of the two Faces' box against the Edge's tolerance; `Within` fails |
| default direction: change of u along the pairs of sides | parameter | the parameter resolution of the Surface; `Within` as section 3 says |
| symmetry σ: nearest node | length | `LINEAR_RESOLUTION`; `Within` fails with `NotSymmetric` |
| rank of the rows of an oblique Edge | pivot | `SINGULAR_PIVOT` relative to the largest pivot |
| G1 to G3 | angle, curvature, rate | the tolerance of continuity of the kernel (open point 2) |

## Contracts

**`OperationsWorld::freeform`.**

- Preconditions (violated = bug): the Faces are distinct Faces of Bodies of the World; the parameters are in their ranges (the feature checked them); edits only with one Face; every node of an entry inside its space.
- Postconditions: every rebuilt Face has a regular, non-rational `NurbsSurface` of the degree asked and of the spans asked or chosen, over its square map; the IDs and names of every object are unchanged; held Edges keep their curves, with tolerances at most `MAX_LOCAL_TOL`, and meet their order within the tolerance of continuity outside the reliefs; free Edges lie on the new Surface exactly; the Body passes the full check; the rebuilt Face crosses no other Face of the Body; the result does not depend on the order of the Faces or on the memo.
- Errors (`FreeformError`, each a code with data, no text):

| Variant | Data | When |
|---|---|---|
| `NoChart` | face, reason `Pole`, `Wraps`, `OutsideSurface`, `Tube` | no square map (section 3) |
| `DirectionNotOnFace` | edge | section 3 |
| `DirectionAmbiguous` | face | section 3 |
| `FreeOnSharedEdge` | edge | section 2 |
| `NoCommonTangentPlane` | edge | section 2 |
| `EdgeOff` | edge, gap | section 6 |
| `ContinuityMissed` | edge, order, measured | section 7 |
| `ToleranceNotReached` | face, deviation | section 7 |
| `Folds` | face, entry (optional) | section 7 |
| `Crosses` | face, other | section 7 |
| `NotSymmetric` | entry | section 4 |

- Parameter errors (`ParameterError`, checked by the feature before the operation): `DegreeOutOfRange { value }`, `SpansOutOfRange { value }`, `ToleranceOutOfRange { value }`, `ExtendOutOfRange { value }`, `RadiusOutOfRange { entry, value }`, `EditsNeedOneFace { count }`, `EntryWithoutPoints { entry }`, `EntryPointOutside { entry, point }`.
- Warnings (`FeatureWarning`): `ConditionUnused { edge }`, `EditsReplaced { entry }`.

**Invariants of the types.**

| Type | Invariant | Established by |
|---|---|---|
| `SquareMap` | regular (no fold, the Jacobian keeps its sign over the domain); the sides of a `Sides` map are the four sides of the Face at the same parameter as their Lanes | its constructors, which fail with the reason of `NoChart` |
| the space of an entry | degree 1 to `MAX_NURBS_DEGREE`, spans ≥ 1, extension ≥ 0 | the feature's parameter check |
| `EditField` | its nodes inside its space | the parameter check |
| `FreeformFit` | valid for the input version and the parameters (without edits) it was made for; B meets the conditions as the acceptance measures them; the columns of Z orthonormal | the operation, step 5 and 6; the memo key |
| memo of the feature | never changes a result: a hit returns what a miss computes | `pm-cache` rules; tested |

## Costs

A realistic World (the module `arena` of `pm-arena`): a part of a few thousand Faces, a Freeform on one to ten of them, nets of 6 × 6 to 30 × 30 nodes, at most 59 × 59. The cost is proportional to the rebuilt Faces and their nets, not to the World, except for the crossing check.

| Step | Cost | Note |
|---|---|---|
| samples (4) | m_u · m_v evaluations of the input Surface, m = spans · max(4, p + 1) per direction: 36 × 36 to 60 × 60 for the defaults and moderate nets | the dominant cost for a procedural Surface (a blend, a loft): about a microsecond per evaluation, a few milliseconds per Face |
| B on a sides map (5) | O(m_u · m_v · (p + 1)) for the separable solve, O(n · (p + 1)²) per factorization | below a millisecond for 30 × 30 nodes |
| B on a box map (5) | the constrained system: O(N · b²) with N nodes and b the band (about (p + 1) · n_v); 59 × 59 at degree 9 is N ≈ 3,500, b ≈ 600: about 10⁹ operations, a second | the reason for `FREEFORM_MAX_SPANS`; measured, and the bound revised with the measurement |
| tolerance mode (5) | the fits of lines per direction (cheap), then a few 2D fits | log₂ `FREEFORM_MAX_SPANS` + a few |
| Π_V (6) | sides: nothing to factor; oblique: the rank-revealing factorization of the rows near the held Edges, O(N_e² · r) with N_e the nodes whose support the Edges cross | once per prepared fit |
| one drag step (7, 8) | the entry's field O(nodes within the radius), Π_V O(N) on sides or O(N · r) oblique, `new_from` over the moved spans, gaps unchanged (Π_V keeps the held Edges; free Edges are exact) | a few milliseconds for 30 × 30 |
| crossings (10) | boxes of the Faces of the Body against the box of the rebuilt Face, then intersections only where boxes overlap, restricted to the moved spans during a drag | the step to measure first in the part tests of section [Tests](#tests) |

**Memory.** Per prepared fit: the samples (m_u · m_v points, 24 bytes each: 86 kB for 60 × 60), B and S (N points each), the frames (3 · N directions), Z (N · r numbers for oblique Edges, none on sides), the carried PCurves. One prepared fit per Freeform feature; the memo holds one entry and drops it when its key changes.

**Dragging.** The drag is a preview of the feature with a changed `edits` (the UI sends `Preview` with the edited definition). The session regenerates the edited feature only (`RegenerationScope::EditedFeature`), from an input World of the same version, so the memo hits and steps 1 to 6 are skipped; what runs is steps 7, 8, 9, 10 and the mesh of the rebuilt Face. The memo is held in the feature by an `Arc` (`pm-cache` `Memo`), not part of its definition, equality or file form, so the copies of the feature that preview and edit make share it. Allocations per drag step: the control points of S and the new Surface; nothing in the inner loops. When the drag ends the UI sends the edit, and the part regenerates downstream as for every edit.

## UI

**Commands.** "Rebuild Face" and "Freeform" in the tab "Surfaces", both creating the feature Freeform (one module in `app/packages/ui/src/features/freeform-feature.tsx`, registered twice with two commands). Rebuild Face opens the page without the section of edits; the tree labels the feature "Rebuild Face" while it has no entries and "Freeform" when it has, a decision on its data only.

**Property page.**

| Section | Fields |
|---|---|
| Faces | selection of Faces (several; one when entries exist) |
| Net | degree u, degree v (1 to 11); spans: fixed (u, v, 1 to 50) or by tolerance (mm); direction (an Edge, empty = automatic); extend (%); shrink (checkbox) |
| Edges | the Edges of the chosen Faces with a tag each: Free (open Edges only), G0, G1, G2, G3; the default shown as the kernel reports it; picking an Edge in the view cycles its tag, as meowNURBS does with its pieces (the same continuity options) |
| Edits (Freeform only) | the entries: picked nodes, frame (world, surface, plane with a plane reference), offset dx, dy, dz, falloff radius, symmetric (a plane reference), enabled, delete |
| Display | the deviation of the rebuild as a colour map on the Face; a key that shows the original Face while it is held |

**In the view.** The net of the Face (nodes and the lines between them) from the view the kernel sends; bound nodes grey (they do not move); nodes picked by a click, Shift adds, a box picks several, Alt picks a row, Alt + Shift a column (the picking is screen computation on the positions the kernel sends). The manipulator of SubD, moved to a module shared by the modes, stands at the picked nodes with the axes of the chosen frame (the kernel sends the frame per node). A drag along an arrow sets the offset of the entry along that axis: the first drag on a selection creates an entry in the space of the current net; further drags on the same selection and frame change that entry. The preview is the full preview of the feature (`fullPreview`), the result itself.

**View from the kernel.** `ReplyBody::Previewed` gets an optional field `freeform: Option<FreeformView>`, as the loft has `connectors`: per rebuilt Face the net (degree, spans, the nodes of S and of B), the bound nodes, the frames per node (world, surface, plane of each entry in use), the Edges with their default and their used condition and the continuity measured, the deviation of B (maximum, mean, where; per vertex of the Face's mesh for the colour map), the `direction` used, and per entry the nodes of the current net it moves and the share kept. The UI computes nothing of it.

**i18n keys** (English and German, as every key):

| Key | Text (English) |
|---|---|
| `token.Freeform` | Freeform |
| `freeform.rebuildFace` | Rebuild Face |
| `tip.freeform` | Move control points of a face rebuilt as a NURBS surface; its edges keep their continuity to the faces beside them. |
| `tip.rebuildFace` | Rebuild faces as NURBS surfaces of a chosen degree and number of spans, keeping their edges and their continuity. |
| `freeform.section`, `freeform.faces`, `freeform.facesHint` | Freeform / Faces / Pick faces of solids or surface bodies. Each is rebuilt on its own. |
| `freeform.net`, `freeform.degreeU`, `freeform.degreeV`, `freeform.spansFixed`, `freeform.spansU`, `freeform.spansV`, `freeform.spansTolerance`, `freeform.tolerance` | Net / Degree U / Degree V / Fixed spans / Spans U / Spans V / Spans by tolerance / Tolerance |
| `freeform.direction`, `freeform.directionHint`, `freeform.directionAuto` | Direction / Pick an edge of the face along which U runs. / Automatic |
| `freeform.extend`, `freeform.shrink` | Extend / Shrink to the face |
| `freeform.edges`, `freeform.edgesHint`, `freeform.free` | Edges / Click an edge to change its continuity. / Free (the labels of G0 to G3 are those of meowNURBS) |
| `freeform.edits`, `freeform.editsHint`, `freeform.frame`, `freeform.frameWorld`, `freeform.frameSurface`, `freeform.framePlane`, `freeform.plane`, `freeform.offsetX`, `freeform.offsetY`, `freeform.offsetZ`, `freeform.radius`, `freeform.symmetric`, `freeform.enabled`, `freeform.deleteEntry`, `freeform.kept` | Edits / Pick control points and drag the arrows. / Frame / World / Surface / Plane / Plane / dx / dy / dz / Falloff / Symmetric to / Enabled / Delete / {n0} % kept |
| `freeform.deviation`, `freeform.showOriginal` | Deviation / Hold {key} to show the original face |
| `error.Operation.Freeform.<Variant>` | one per variant of `FreeformError`, with `{o0}` for the Edge, Face or entry and `{n0}` for numbers |
| `error.Parameter.<Variant>` | one per new variant of `ParameterError` |
| `warning.Freeform.ConditionUnused`, `warning.Freeform.EditsReplaced` | The condition on {o0} is not used: no chosen face has this edge. / Entry {n0} was made on another net and is applied approximately. |

## Translation of old files

The old feature `freeform` (created by the old commands `rebuildFace` and `freeform` alike; the old UI labelled it by whether it had edits) becomes `FeatureSpec::Freeform`. The translator (`kernel/crates/testing/src/fwpart`) gets a module for it, called for `type: "freeform"`.

| Old field | New | Rule |
|---|---|---|
| `faces` | `faces` | the Face references located by the `located.faces` block (points with normals), as for every old Face reference |
| `degreeU`, `degreeV` | `degree` | as they are (old range 2 to 9 lies in 1 to 11); missing: 5 |
| `spansU`, `spansV`, `useTolerance`, `tolerance` | `spans` | `useTolerance` true: `Tolerance { tolerance }` (missing: 0.01 mm); else `Fixed { spansU, spansV }` (missing: 1) |
| `direction` | `direction` | null: none; an Edge reference: located as the translator locates old Edge references (by their point) |
| `extend` | `extend` | percent / 100; negative values were read as 0 |
| `shrink` | `shrink` | as it is; missing: true |
| `edges` | `edges` | every Edge of every Face gets an explicit condition: the old entry where there is one (`Free`, `G0` to `G3`); otherwise the old default, which the translator evaluates on the translated input: `Free` on an open Edge, G1 where the two Faces are tangent within one degree along the Edge (the old rule, a named constant of the translator), G0 otherwise. So the result does not depend on the difference between the old and the new default. |
| `edits` | `edits` | per entry, below |

**An entry.**

| Old | New |
|---|---|
| `of` [nu, nv] | the space: degree = the feature's degree, spans = of − degree per direction, extension = the feature's `extend`; where of − degree < 1, degree = of − 1 and spans = 1. This is exactly the space whose Greville places the old implementation matched old nodes to when the net size had changed (`resolve_points` in the old `edits.rs`). |
| `points` [[i, j]] | the nodes, transformed by the symmetry τ of the square that takes the old net's orientation to the new one (below) |
| `frame` `world`, `surface`, `plane` + `plane` | the same frame; the plane reference translated as for sketches (`{"kind": "std"}` the base planes) |
| `dx`, `dy`, `dz` | the offset; a number as it is; an expression (`"=back"`) needs its evaluated value from the located block, otherwise `TranslationError::Unsupported` (the kernel has no expressions); the axes of `world` are the same in both kernels (the old standard planes are the base planes), and so are the axes of a `plane`; in `surface` the offset is re-expressed in the new frame, whose u and v change with τ while the normal does not |
| `proportional` | `radius` |
| `symmetric` | `symmetric`, the plane reference translated |
| `disabled` | `enabled` = not `disabled` |

**Orientation of the net.** The old net was laid by an affine box in the old parameter plane, turned to the smallest area or along the old `direction`; the new net by the square map of section 3. On a four-sided Face whose old box was its own rectangle (an iso-parametric Face, the case of every Face of the corpus checked so far), the two nets have the same nodes up to a symmetry τ of the square: the translator compares the corners of the old net (from the located block) with the corners of the new square map, takes τ as the symmetry that maps each old corner to the nearest new one, writes the `direction` that reproduces it, and transforms the nodes of every entry by τ. On every other Face the nets differ: the translator places each node of an entry at the old position in space (from the located block), finds the nearest node of the entry's space in the new square, records it in the translation log as approximate, and does not fail.

**What the result is.** The base nets of the two kernels are fits of the same Face under the same conditions and differ within their fit errors; an entry in the same space with the same nodes and offsets moves the same nodes by the same amounts. Where the old implementation differs: it rebuilt the Faces of the list one after another, each meeting the ones before; the new feature is independent of the order (section 2), and the results differ within the fit error at Edges between two rebuilt Faces. The old implementation allowed held Edges to be off by up to three times its fit tolerance plus 0.01 mm; the new one allows `MAX_LOCAL_TOL` (open point 3). The old implementation refused periodic Faces and G2 or more on Edges oblique to the net; the new one builds them, which no old file contains.

**What the translator needs in the located block** (a new block `freeform`, per Face name):

| Key | What |
|---|---|
| `corners` | the four corner nodes of the old net in space, in the order (0, 0), (n, 0), (0, m), (n, m) |
| `nodes` | for every entry and every picked node its position in space on the old base net (only needed for Faces with a box map) |
| `offsets` | for every entry the evaluated (dx, dy, dz) where they are expressions |

The locator that writes `located` blocks for old parts was not found in this repository nor in the old one; the block `freeform` has to be added to it.

**The old corpus.** Fifteen old parts contain the feature (in `tests/fixtures`, `tests/real-parts`, `tests/probe-parts`, `tests/user-check` and `hard-bugs` of the old code base). All use `extend` 0, `shrink` true, no `direction`, no `edges`. Degree 5 with one span in most; `classa-freeform` and `p06-mouse-freeform` degree 5 with 2 × 3 spans and an entry in the frame `surface` with an expression for `dz`, a falloff of 1 to 2 and symmetry about the old standard plane `right`; `fillet-keeps-to-a-chamfer-edge-180809` and `chamfer-slot-rim-mitres-160114` an entry in the frame `world` on a 6 × 6 net; `fillet-top-rim-of-a-fill-215541` and two parts of `hard-bugs` degree 2 with an entry on a 3 × 3 net; `classa-rebuild-face` eight Faces without entries. In every entry `of` equals the net of the feature, so no entry is re-expressed.

## Tests

**Unit tests** (every public function, normal case and the special cases its description names; the special case against the general one):

| Function | Tests |
|---|---|
| Coons map of four sides (moved) | From Faces' existing tests pass unchanged; four lines of a rectangle give the affine map |
| `SquareMap::Sides` | an iso-parametric Face gives an affine map (special against general); the PCurves of the sides are grid lines at the same parameter; continuation beyond the sides along end tangents |
| `SquareMap::Box` | the tight box of a Face, the domain with `shrink` off; the PCurves carried exactly (a circle into an ellipse); `Pole`, `Wraps`, `OutsideSurface` |
| `NurbsSurface::refined` | the same Surface at samples within rounding; no new knots: identity; degree elevation and knot insertion together |
| `KnotVector::greville` | uniform clamped knots; against the mean of the knots |
| `SurfaceDerivatives::matched_cross_derivative` | G1 keeps the length and lies in the tangent plane; G2 sets the normal part only; G3; an own derivative already matched is returned unchanged; a flat other side |
| the constrained solver with a distance term | a plane fitted exactly; a quarter cylinder within the fit accuracy with G1 sides measured; the separable solve on a sides map equals the general solve (special against general) |
| Π_V | D in V unchanged; held sides: exactly rows 0 to k zeroed (special against the general null-space projection on the same net); an oblique Edge: the displacement and its cross derivatives vanish at the samples within rounding |
| `EditField` | identity in its own space; exact refinement into a nesting space; least squares otherwise; falloff weights; σ for each of the eight symmetries; `NotSymmetric` |
| `face_sides` (moved) | its existing tests |
| crossings with neighbours | two Faces sharing an Edge that cross away from it; two that only touch along the Edge do not cross |
| `EdgeMut::replace_curve`, `VertexMut::set_point` | the full check passes after a consistent replacement |
| `OperationsWorld::freeform` | every row of the table of cases that the operation decides |
| `Feature::Freeform` | references, defaults, `EditsNeedOneFace`, names unchanged, suppression, the memo gives the same result as no memo |
| protocol, file | round trip of the definition |

**Part tests** (`kernel/parts/freeform/`), each with counts, volume, area and the measured continuity at its held Edges:

| Part | What it shows |
|---|---|
| a block, its top Face rebuilt | a plane rebuilt exactly; nothing else changes |
| a block with a round of 5 mm on one Edge, the round rebuilt | G1 by default to both planes, G0 at the ends; the deviation below the fit accuracy at degree 5 |
| a strip between two quarter cylinders (an extruded sheet), G2 to both, a crown of the middle nodes along the normal, at lengths 30 and 50 and crowns 2 and −1 | the edit stays in the middle and G2 holds; the lift is the same at both lengths, and at the crown −1 half of the lift at the crown 2 in magnitude (the acceptance case of the earlier implementation) |
| eight Faces of a class-A part rebuilt together | Edges between rebuilt Faces; the result is the same for the Faces in another order |
| a sheet of one Face with open Edges and an edit at a corner | free Edges follow; Vertices move |
| a plate with a hole, the plate Face rebuilt with an edit near the hole | box map, an oblique held Edge, the share kept below one |
| a lofted Face in tolerance mode | the spans chosen; the deviation within the tolerance |
| a trimmed spline Face with `shrink` off and with `extend` | the net over the domain; beyond the Face |
| a symmetric Face with a symmetric entry, then the block widened | still symmetric after regeneration |
| an entry in a plane frame, a disabled entry | the frames; disabled ignored |
| an edit that folds the Face; an edit that pushes the Face through the opposite Face | `Folds` with the entry; `Crosses` |
| an upstream change of the Face (a longer extrusion) with edits | the net size kept; edits at the same places |
| the fifteen old parts of the corpus | translated and regenerated; counts, volumes and areas against the old results within the fit tolerance |

**Comparisons** (to be run by the user; nothing here depends on them):

- A block 40 × 30 × 20 mm with a round of 5 mm on one top Edge; Freeform there on the round with all boundaries Tangent, the middle pushed out by 1 mm; here a Freeform with G1 on the round's long Edges and the middle nodes moved 1 mm along the normal. Compare the continuity measured at the boundaries, which configurations fail, and the time of a rebuild; not the shape, which the two define differently.
- The same with boundaries Curvature: whether the reference holds G2 at a Face whose net has too few rows, and what it reports.
- A four-sided fill of a sheet pushed until it crosses the opposite wall: whether the reference refuses the crossing.
- The timing of a drag: the time from a change of the push to the updated Face, on a Face of 20 × 20 control points here.

## Open points

1. **How conditions are met, shared with meowNURBS.** The principle here is strict priority: conditions first (position, then each order within what the orders before leave free), then the distance to the Face. meowNURBS meets its derivative conditions as weighted rows beside its energy and its positions by multipliers. One solver must serve both. On a sides map both ways give the same (the rows of the net are fixed exactly). On oblique Edges they differ. Recommendation: strict priority, with the rank of each order decided by the pivot rule, for both features, because it needs no weights; adopt it in the clean-up of meowNURBS if its tests agree, otherwise Freeform takes the meowNURBS mechanism for oblique Edges (one implementation either way). Build Freeform's sides map first, which does not depend on this decision.
2. **The tolerance of continuity in the kernel.** Acceptance of G1 to G3 needs a tolerance the kernel owns (today `ContinuityTolerances` come from the UI, and meowNURBS has the same need). Recommendation: one rule for all orders, the mismatch of order k times lever^k / k! (the gap it makes over the lever, the diagonal of the Face's box) against the tolerance of the tangency rule of the kernel; for G1 that is the rule of `joins_smoothly_along`. To be signed off together with meowNURBS.
3. **Held Edges and `MAX_LOCAL_TOL`.** The kernel caps the tolerance of an Edge at 1 µm; the old implementation allowed up to 0.01 mm and more. A net of degree 5 with one span along a long arc of a large radius may miss 1 µm. Recommendation: keep the cap; in the mode `Tolerance` the spans grow until the Edges hold; in the mode `Fixed` the feature fails with `EdgeOff` and the gap, and the UI suggests the spans that hold; measure the corpus before deciding whether old parts need more.
4. **Tube Faces.** A periodic net around a tube follows from the rule (the rings are the held sides). Recommendation: build it in a second stage; until then `NoChart { reason: Tube }`, as the earlier implementation refused periodic Faces. No old file contains one.
5. **The automatic turn of the old box.** The old implementation turned the box of a Face without four sides to the smallest area. That decision flips with small changes of the Face and moves every edit. Recommendation: drop it; the box follows the `direction` Edge or the u axis; old Faces with a turned box are translated by place (approximate, logged).
6. **Several Faces into one Surface.** Not part of this feature. Recommendation: a separate command later, a fill over the boundary of the union with the Faces as the distance term (the same solver).
7. **Edits on several Faces.** Recommendation: one Face, as the old feature; lift it later by giving each entry its Face.
8. **One feature, two commands.** Recommendation: as specified, as the old application did.
9. **Expressions.** The kernel has none; offsets that were expressions are translated as their values and lose their link. Recommendation: accept until the kernel has variables.
10. **Moving free Edges and Vertices.** The topology can replace a Surface and a PCurve but not move an Edge to another curve or a Vertex to another point. Recommendation: the two setters of section [Algorithm](#algorithm), with the caller's duties as preconditions, checked by the full check in the tests; not a rebuild of the Body.
11. **Crossing check during a drag.** Its cost is not known. Recommendation: run it in every preview, restricted to the spans that moved, and measure; only if it is too slow decide what a preview may leave out.
12. **A geometric instead of the parametric space V.** Moves of the row next to a G1 side within the tangent plane of the other side would keep G1 and give the user more freedom near held Edges. Recommendation: no (section 1); revisit if users ask for it.

## Links to add

- [README.md](../../README.md): an entry "Freeform, Rebuild Face" in the list of features of the tab "Surfaces", linking here.
- [meownurbs.md](../meownurbs.md): in its open points and in its section on layers, that the targets of continuity, the Vertex rule and the solver are shared with Freeform (section 8 here), and open point 1 here.
- [subd.md](../subd.md): at From Faces, that the four sides and the Coons map move to lower crates and are shared with Freeform; at the manipulator, that it moves to a shared module.
- [nurbs-extension.md](../nurbs-extension.md): that `extend` and `shrink` off evaluate Surfaces by its rule of the regular range.
- [delete-and-patch.md](../delete-and-patch.md): that merging Faces into one Surface is not Freeform (open point 6 here).
- [surface-features.md](../surface-features.md): Freeform among the features of the tab "Surfaces".
