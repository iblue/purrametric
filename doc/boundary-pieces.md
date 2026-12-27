# Pieces of boundaries: sketch curves cut at their intersections, edges split at sketch points, tangent chains

**Status:** signed off by the user on 2026-12-01: edges are cut by the points sketches hold on them, without ceasing to be one edge (a reference that needs the edge still gets it); sketch curves are cut at crossings, ends of other curves and point entities; a tangent chain stops where it branches.

## Goal

A filled surface (meowNURBS, [meownurbs.md](meownurbs.md)) is bounded by what the user picks: today whole edges of bodies and whole entities of sketches. Three things are missing to bound it by what the model shows:

1. **Pieces of sketch curves.** A region of a sketch is bounded by the pieces of its curves between their intersections ([surface-features.md](surface-features.md), the profile table), but a curve can only be picked as a whole. The user wants to pick the pieces, as the regions show them.
2. **Edges cut at sketch points.** A curve of a sketch that ends on an edge of a body, or a point pierced through it, leaves nothing to pick between the point and the ends of the edge: the fill cannot run along it only up to that point.
3. **Tangent chains.** A boundary often runs along a chain of edges or curves that continue each other tangentially. The user wants to select such a chain with one command from the context menu.

## Principle

**A boundary is made of the pieces its curves are cut into, and a curve is cut at every point where something meets it; the curve stays whole.** Sketch curves are cut where curves of the sketch meet them and where points of the sketch lie on them; edges of bodies are cut where points of sketches lie on them. A piece is the curve over a range: an object of its own, picked, named and referenced where a field takes pieces, while the entity or the edge stays one object for everything that takes it whole. A tangent chain is the set of curves (or pieces) that continue each other tangentially, decided by the kernel's rule of tangent joints.

**What a pick yields follows from what is asked:** where a field takes pieces, the piece under the pointer; elsewhere the entity or the edge, as today. A curve without cuts has one piece, which is the curve itself.

### 1. Pieces of sketch curves

A curve of a sketch that is not construction geometry is cut at every point of the sketch that lies on it inside its range: where another curve crosses or touches it, where another curve ends on it, and where a point entity of the sketch lies on it. A piece runs between two neighbouring cuts, or a cut and an end of the curve. Construction geometry neither cuts nor is cut: it is not part of what the sketch yields. Centres of arcs and ellipses are no points drawn on a curve and cut nothing.

| Curve | Pieces |
|---|---|
| no cut inside its range | one piece, which is the entity: picking it picks the entity, as today |
| cut at k places | k + 1 pieces (k for a closed curve, cut at k ≥ 1 places) |
| a closed curve cut at one place | one piece from the cut around to it |
| two curves that overlap along a stretch | cut at both ends of the stretch; the stretch is a piece of each |

A piece is named after its entity with a piece link whose evidence is what cuts it at its two ends, in the direction of the entity: the entity or the point entity at each cut, or the end of the entity itself (`Line 1 ‹Piece: start, Arc 2›`). Where one evidence occurs twice on one entity (a line that crosses a spline several times), the pieces are ranked along the entity, as twins are. A reference to the entity reaches all its pieces (`Contains`, as today for split entities); a reference to a piece whose cuts changed resolves as the naming resolves any piece.

Pieces are found by the arrangement that finds the regions, keeping the dangling pieces that the regions drop. The kernel reports them with the sketch (their polylines and middles), the viewer picks the piece under the pointer, and the fill takes a piece as a curve over its range. Where else pieces are taken (the curves of a surface profile, a sweep path, a loft section) is an open point.

### 2. Edges cut at points of sketches

An edge of a body is cut at every point of a later sketch that the sketch derives from that edge and that lies on it within the tolerance of the edge: a point pierced through it, and a point held on the curve converted from it (by `PointOnCurve`, at its middle by `Midpoint`, at a fraction of its range by `CurveFraction`; also the end of a curve held there). The edge stays one edge of its body: no feature changes the world for it, and every reference to the edge gets the whole edge. Its pieces are objects of the state after the sketch, as the pieces of sketch curves are: the edge over the range between two neighbouring cuts or a cut and a vertex, with the faces of the edge (so that a fill meets them with its continuity).

| Point of the sketch | Cuts |
|---|---|
| pierced through the edge | the edge, at the pierce point |
| held on the curve converted from the edge by any constraint that holds a point on a curve (on it, at its middle, at a fraction of its range), inside its range | the edge, at the point, where the point lies on the edge in space (always in a spatial sketch; in a planar sketch only where the edge lies in its plane) |
| at a vertex of the edge, or within the tolerance of one | nothing: the edge already ends there |
| only near the edge, not derived from it | nothing: a cut is decided by what the sketch says, not by a search for coincidences |
| of several sketches on one edge | the edge at all of them, in the state after the last |

A piece of an edge is named after the edge with a piece link whose evidence is what cuts it at its two ends, in the direction of the edge: the point of the sketch, or the end of the edge itself (`Edge ‹Piece: start, Point 3 of Sketch 2›`).

### 3. Tangent chains

The tangent chain of an edge is that edge and, from each of its ends on, every edge that continues it tangentially at a vertex where it is the only edge that does, until the chain branches, turns at a corner or closes. Tangency at a vertex is the kernel's rule of a tangent joint ([`CurveChain::joint`]): the angle between the arriving and the leaving tangent times the length of the shorter edge within the tolerance of the vertex. The same holds for a piece of a sketch curve among the pieces of its sketch, at their common points, within the linear resolution.

| At an end of the chain | The chain |
|---|---|
| exactly one other edge continues it tangentially | goes on with it |
| none does (a corner, a boundary that ends) | ends there |
| two or more do | ends there: the branch is the user's choice |
| it arrives at the first edge again | is closed |

The kernel answers the question (a query of the protocol, `tangentChain`, with the picked object; the UI computes no geometry). The context menu of an edge, and of a curve of a sketch, offers "Select tangent chain"; in a page whose field takes edges or curves it fills the field with the chain.

## Order of the work

1. Tangent chains of edges and of sketch curves: the rule in the topology (one function, which the sweep's `is_smooth` uses too), the query, the context menu in the model and in pages. Small, and useful for every boundary.
2. Pieces of sketch curves: the arrangement that keeps dangling pieces, their names and their object kind (`Located::SketchPiece`, `EntityKind::SketchPiece`), the report and the picking by what a field takes, the fill taking them; tangent chains of pieces. **Done, except the tangent chains of pieces** (see below).
3. Pieces of edges: the cuts from the points of later sketches, their names and their object kind (`Located::EdgePiece`), the report and the picking, the fill taking a piece as the edge over its range. **Done** (see below).

## What step 2 built

- **One arrangement.** Steps 2 to 4 of the regions (intersections, nodes, cutting every curve at its nodes) are one function, `Sketch::cut_curves`, which takes the curves and optionally marks: points that cut every curve they lie on. The regions call it with the curves of every entity that is no construction geometry and no marks, then join the edges lying on each other and drop the bridges as before. The pieces (`Sketch::pieces`, module `pieces` of the sketch crate) call it with the curves that are cut into pieces (`Sketch::is_cut_into_pieces`: no construction geometry, no text, no point entity, no plane) and the points of all point entities as marks, and keep every edge of a curve that has a cut inside its range, without joining edges that lie on each other. A spatial sketch has no pieces, as it has no regions: its curves are not intersected in space.
- **Names.** A piece is its entity with a link `Piece` in the sketch whose key is `Evidence::Around` of what bounds it at its two ends: at an end of the entity the point of the sketch there, at a cut every other curve and every point entity at that node. Pieces of one entity share one split group (`SplitGroup::ranked`), so pieces with equal evidence are ranked by their boxes, as twins are. The evidence is a set, as for every `Around`; the direction of the entity is not part of it (`Line 1 ‹Sketch 1: Piece, Around(Line 2, SketchPoint 1)›` rather than the ordered `‹Piece: start, Line 2›` sketched above), which the ranking makes up for where two pieces of one entity have the same cuts at their ends. The relation of names gives the rest: a reference to the entity relates to each piece as its whole (`Inside`), a reference to a piece to the uncut entity as a piece of it (`Contains`).
- **Objects of the state.** `SketchEntry::pieces` forms the pieces on first use and keeps them (`Cache`), so that a regeneration that takes no piece does not pay for a second arrangement (forming them with every sketch nearly doubled the curve evaluations of the sketch features in the part tests). `Located::SketchPiece(sketch, index)` and `EntityKind::SketchPiece` (file form `SketchPiece`) are the new kind; the candidates of a piece are the pieces of the named sketches and the entities that are their own only piece (uncut), so that a reference to a piece whose cuts are gone takes the whole entity. Where the pieces of a sketch cannot be formed (a chain of point entities closer than the linear resolution, which the regions do not see), the sketch offers none, and a reference to one fails with the error of the sketch (`State::piece_failure`).
- **Report and picking.** `SketchDisplay.pieces` (protocol 54) carries every piece with its entity, polyline and middle. The viewer draws a piece on its curve only while it is emphasized (`SLOT_FLAG_EMPHASIZED_ONLY`), and picks pieces (`sketchPiece`) only where the active field takes them; there a curve without pieces is picked as the entity. The meowNURBS boundary and guides take `sketchPiece` before `sketchCurve`; the tag of a piece stands at the middle of the piece.
- **The fill** resolves a piece to the curve of its entity over the range of the piece, named after the piece, so that two pieces of one entity are no twins and a failure of the fill names the piece.
- **Not done:** the tangent chain of a piece among the pieces of its sketch (the query `tangentChain` and the context menu take edges and whole curves only).

## What step 3 built

- **The points a sketch puts on an edge.** `Sketch::points_on_sources` (module `sources` of the sketch crate) lists what the sketch says about where its points lie on the model: every point a derivation yields from one source alone (a pierce point), and every point that lies by the structure of the sketch on a curve a derivation yields from one source alone (`Sketch::points_on`: the constraints that hold a point on a curve, `PointOnCurve`, `Midpoint` and `CurveFraction`, on a converted edge, also the end of a curve held there), each with the name of that source. A point yielded from several sources together lies on none of them alone. The features resolve each source as an edge in the state at hand, so a point cuts the edge its source is named by today, also after later features split it.
- **The cut.** `State::edge_pieces` (module `edge_piece` of the features) projects each such point onto the edge and cuts where it lies on the edge within the sum of the tolerances of the edge and of a solved sketch (the linear resolution). This one test covers the rows of the table: a point on the projection of an edge into a plane the edge does not lie in is off the edge in space and cuts nothing; a point within the tolerance of a vertex cuts nothing; places of one sketch within the tolerance of each other are one cut. A piece ends at a cut or where the curve of the edge does not continue: an end of an open edge, or of a ring edge (no vertices) whose curve has no period. Only a ring on a periodic curve has a piece across the start of its range, and there the parameter of a place lies in [t0, t1).
- **Names: one link per sketch.** The table named a piece with one link `Piece` and the evidence of its two ends in the direction of the edge. With several sketches on one edge, a single link would have to name one sketch: the last one, so that a reference to a piece made before another sketch cut the edge would no longer find it. Instead each sketch cuts the pieces the sketches before it left, in the order of the sketches in the state, as features split faces one after the other: a piece is the name of the piece it was cut from with a link `Piece` in that sketch, whose key is `Evidence::Around` of what bounds it at its two ends (the points of the sketches at a cut, the vertex at an end of the edge), the pieces of one cut sharing a split group ranked by their boxes, as in step 2. A reference to a piece that a later sketch cut relates to the pieces cut from it as their whole (`Inside`).
- **Objects of the state.** `Located::EdgePiece(edge, index)` and `EntityKind::EdgePiece` (file form `EdgePiece`, without a new version of the format). The candidates of a piece of an edge are, per edge that shares its root, its pieces, or the edge itself where nothing cuts it. `State::locate` recognizes the form (links `Piece` of sketches of the state with the evidence `Around`) before the sketches, so that a piece of an edge forms no pieces of a sketch. The pieces are formed when asked for and not kept: the state changes in place while a feature runs, and a cache would have to follow every change of the world and of the sketches. Forming them costs a resolution per source of a point put on one and a projection per such point.
- **Report and picking.** `ModelView.edgePieces` (protocol 55) carries every piece of every cut edge with its edge, polyline and middle, also for sketches that are hidden: the pieces are objects of the state, not of the display of a sketch. The viewer draws a piece with the edges, only while it is emphasized, and picks pieces (`edgePiece`) only where the active field takes them, the pieces before the edges; there an edge without pieces is picked as the edge. The meowNURBS boundary and guides take `edgePiece` before `edge`.
- **The fill** takes a piece as its edge over the range of the piece (`MeowSource::Edge` with a range): an end at an end of the edge's range is the vertex there, any other a point of the edge's curve within its tolerance; the face of the edge stays the face of the piece, for the continuity.
- **Not done:** tangent chains of pieces of edges; a feature that takes a piece of an edge does not consume the sketches that cut it.

## Open points

- Whether the curves of the profiles of Extrude, Revolve and Rib as surfaces, sweep paths and loft sections take pieces as well. meowNURBS and Planar Surface take them.
- Whether a construction point entity cuts (here: every point entity cuts; construction curves do not).
- Pieces of the curves of a spatial sketch, which need the intersection of its curves in space.
- Tangent chains of pieces of sketch curves (from step 2) and of pieces of edges (from step 3).
