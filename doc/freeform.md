# Freeform

Status: signed off; the first stage, the sides map, is built through every layer from the geometry to the UI and the translation of old files (section [State of the implementation](#state-of-the-implementation), with what it does not build yet). The stage for class A work, specified in [class-a-surfacing.md](class-a-surfacing.md), is built on it and changes three decisions of this document: entries on several Faces, a miss of G1 to G3 is reported instead of refused, and the targets of a held Edge can be set (another Edge, tension, fullness).

This document specifies the feature **Freeform**: the Surfaces of chosen Faces are rebuilt as B-spline nets of a degree and a number of spans the user chooses, and the user moves control points of the net while every Edge of the Face that is held keeps its continuity to the Face beside it. The topology of the Body does not change: every Face, Edge and Vertex keeps its name, only geometry and tolerances change. The one exception is a Face whose net cannot reach an Edge it shares: it comes off its Body as a sheet of its own (section [A Face whose net does not reach an Edge](#6a-a-face-whose-net-does-not-reach-an-edge)). The same feature without moved control points is the command **Rebuild Face**. It replaces the feature `freeform` of the earlier application, whose files must open with it (section [Translation of old files](#translation-of-old-files)). How the code is documented is in [writing-docs.md](writing-docs.md).

## Goal

Two commands in the tab "Surfaces", one feature:

- **Rebuild Face:** pick Faces of solids or sheets; each gets a Surface that is a non-rational B-spline net of degree p_u × p_v and n_u × n_v spans (or as many spans as a tolerance needs), as near to the Face as the net allows, meeting the Faces beside it along every held Edge with the continuity set per Edge (G0 to G3). Typical uses: a Face of many patches or a high degree (a fill, a loft through many sections, an imported spline) made light and fair; a Face brought to a degree a downstream system needs; a Face made editable by control points.
- **Freeform:** the same on one Face, and then the user picks control points of its net and drags them, in the world, along the Face (u, v, normal) or in a plane, with a falloff to the points around and mirrored about a plane. Where a move would break a held Edge, the moved points that the Edge holds stay; the rest moves exactly as dragged.

The result is the same Body with the same names. Edits survive regeneration: after an upstream change the Face is rebuilt and the edits are applied again at the same places of the Face, in the same frames (a push of 2 mm along the normal stays a push of 2 mm along the normal of the changed Face).

What is not part of it: several Faces merged into one Surface (that is a fill over the boundary of their union, see [meownurbs.md](meownurbs.md) and [delete-and-patch.md](delete-and-patch.md)); a control cage (that is SubD, see [subd.md](subd.md)); new Edges or Faces of any kind.

## Principle

### 1. One rule: the nearest net that keeps the held Edges

**Rule: each chosen Face gets the Surface S, among the B-spline nets of its space (degree, spans and square map, section 3), that first meets the conditions of its held Edges, in the order of their importance (position, then tangent, curvature, rate of curvature), and then lies nearest to the Face moved by its edits. The moves the user enters are moves of control points; a control point that a held Edge binds does not move.**

Written out with the base net B (the net that meets the conditions and lies nearest to the Face without edits, the "rebuild"), the displacement D of the control points that the edits add up to (section 4), and V the linear space of displacements of the net that vanish along every held Edge, together with their derivatives across it up to the order of that Edge:

S = B + Π_V(D)

Π_V is the orthogonal projection onto V in the space of control points (the sum of the squared displacements of the control points is the measure of change). V is meant exactly: a displacement of V leaves every point of every held Edge where B has it, not only samples of it. For a tensor-product net that fixes what V is, and with it what such a net can hold:

- **V is the space in which every bound control point stays.** A displacement of the net is one polynomial on every span. It vanishes along a curve through the inside of a span only if that polynomial vanishes on the curve, and for a curve that is no line of the grid that leaves nothing a held Edge could rely on (section [Rejected](#rejected)). So a control point is **bound** by a held Edge if its basis function, or a derivative of it across the Edge up to the order of the Edge, is not zero somewhere on the Edge (section 5), and Π_V sets the displacements of the bound control points to zero and changes nothing else.
- **Along a side of the net** (section 3) the bound control points are the first k + 1 rows at that side (k the order of the Edge): the value and the first k derivatives across a side of a clamped net depend on those rows only. This is the behaviour of the earlier implementation.
- **Through spans** (a trimmed Face) every control point of every span the Edge passes is bound, (p_u + 1) · (p_v + 1) per span. A net of few spans is then bound as a whole, and an edit needs spans that no held Edge passes. This is a property of tensor-product nets, not a choice: the Edge keeps its Curve, the Curve is no line of the grid, and a polynomial piece that moves does not keep it.
- **A displacement that moves no bound control point** (D in V) is taken exactly: a control point dragged by 2 mm moves by 2 mm. The share of each edit that is kept is reported.
- V holds the continuity of B exactly, which is stricter than geometric continuity: a move of the row next to a side within the tangent plane of the Face beside would keep G1 too, and is not offered. The stricter space is linear, the same for the three coordinates, and keeps every order of B at once.

What B itself can hold follows from the same fact. Along a side of the net its rows are fitted to the Edge and to the targets of its continuity, and the gap that is left is the error of a fit of curves. Along an Edge through spans, B meets the Edge as near as its spans allow. Either way the gap is measured, becomes the tolerance of the Edge, and beyond what the Edge bears the Face comes off its Body (sections 6a and 7). The edits do not change it.

**How B stands for the Face.** "Nearest" is meant point by point, as the rebuild of a curve means it ([edit-curve.md](edit-curve.md), principle 2, carried to two parameters): B at (s, t) stands for the point of the input Surface at Q(s, t), Q the square map of section 3, and B is the net whose sum of the squared distances between B(s, t) and the input Surface at Q(s, t), over places that lie evenly in the square, is least among the nets that meet the conditions. The sum stands for the integral of the squared distance over the square; it is a linear least squares with one solution. The rule carries every part of the curve's rule:

- **The correspondence is Q, and its parameters are not corrected.** The curve's rebuild corrects the parameters of its places by the number of rounds of the earlier application, so that the base of an old file is the base its moves were made on; the earlier application's rebuild of a Face corrected none (its base is the fit at the fixed parameters of its map), so the number here is zero. A correction would also move the places along the held sides, where Q is fixed by the Edges. An orthogonal fit (every place at its foot on the net, carried to convergence) is not the base: its sum has a valley along the Surface in which the control points slide, and where they stop is a property of the end rule, not of the Face ([edit-curve.md](edit-curve.md), open point 2).
- **Places.** Per span and direction 4 (p + 1) places, evenly in the square with the ends of the span included, p the degree in that direction (`REBUILD_PLACES_PER_POINT` = 4 per control point of a span, the number the rebuild of a curve measured: p + 1 places determine a span, and four times as many make the sum stand for the integral up to degree 11, where a fixed number per span fails the high degrees); along each held side the same number per span. Nothing is placed by the patches of the input Surface or by the pieces of its Edges, so that a Face whose Surface is cut into more patches gives the same base.
- **Deviation.** The largest distance of a point B(s, t) from the point of the input Surface at Q(s, t) that it stands for. Every point of the one Surface has its partner on the other, so this distance bounds the largest distance between the two Surfaces both ways from above; it can be larger where B slides along the Face, never smaller. A deviation measured at the places of the fit alone lies below the true one ([edit-curve.md](edit-curve.md), open point 3): between two places a peak rises above both. So every place that is higher than its neighbours and at least three quarters of the highest is followed to the top of its peak between them, along s and along t in turn (`FreeformBase.deviation`). A place more than an eighth of a half wave from its peak does not occur with 4 (p + 1) places a span, which is where the three quarters come from. The distance point by point needs no projection onto a Surface, and it is the measure whose square the fit makes least.

The rule is the same for one Face and for several, for solids and sheets, for Faces with and without holes. Faces are rebuilt independently of each other (section 2 makes the targets of an Edge between two rebuilt Faces the same for both), so the result does not depend on the order of the Faces in the list.

### 2. The targets of a held Edge

**Rule: an Edge is held to what is on its other side in the result. For an Edge between a rebuilt Face and a Face that stays, that is the Face that stays. For an Edge between two rebuilt Faces it is the mean of the two input Faces, the same target for both, so that the two results meet each other. For an open Edge (one Face) it is the input Face itself.**

The condition of order k at a sample of the Edge, with d the direction across the Edge in the parameter plane of the net, follows section 2 of [meownurbs.md](meownurbs.md) (one implementation for both features, see section 8):

| Order | Condition | Target |
|---|---|---|
| G0 | S = C(t), the curve of the Edge | the curve of the Edge, which stays (section 6) |
| G1 | S_d · n = 0, n the normal of the other side | S_d of the pass before, turned about the tangent of the Edge into the tangent plane of the other side, keeping its length |
| G2 | S_dd · n = II(S_d, S_d) of the other side | S_dd of the pass before, its normal part set to the normal curvature of the other side along S_d |
| G3 | the third-order term of the other side along S_d | S_ddd of the pass before, its normal part set to that term |

The mean of two input Faces at an Edge between two rebuilt Faces is taken per order: the normal is the normalized sum of the two oriented normals (both Faces belong to one Body and are oriented alike, so the sum is the common normal where they are tangent and the bisecting normal where they are not); the normal curvature across the Edge and its rate along the direction across are the means of the two Faces' values in the common normal. Where the sum of the two normals vanishes (the two Faces fold back onto each other along the Edge) there is no common tangent plane. The decision is `classify(|n_A + n_B| · lever, tol)` at every sample, with the lever the diagonal of the box of the two Faces and tol the tolerance of the Edge (an angle times a lever, as every decision on directions): `Greater` gives the common normal; `Within` fails with `NoCommonTangentPlane { edge }` if G1 or more is asked (G0 needs no normal); `Less` cannot occur for a length and is a bug.

The side of a G1 target is given by the orientation of the Lane of the rebuilt Face, as in meowNURBS: the Face continues on its own side of the Edge. It is never a comparison of measured directions.

**Default per Edge:** an open Edge is `Free` (no condition: it moves with the new Surface, section 6). A shared Edge is G1 where its Faces join smoothly by the tangency rule of the kernel (`FaceAlgorithmsEdgeRef::joins_smoothly_along`, the rule the `smooth` flag of an Edge records), G0 where they do not. The user sets any Edge to G0 to G3, and an open Edge also to `Free`; `Free` on a shared Edge fails with `FreeOnSharedEdge { edge }` (an Edge of two Faces cannot follow one of them).

**Vertices.** Where two held Edges of a Face meet at a Vertex, their conditions must be compatible there. The rule is the one of section 3 of [meownurbs.md](meownurbs.md), shared: the lowest order at which they are not compatible gives way at that Vertex over a relief; position never gives way.

### 3. The square map: where the net lies on the Face

The net has a domain, the square [0, 1]² extended by `extend` on every side, and the **square map** Q maps the square into the parameter plane of the input Surface of the Face. The base fit samples the input Surface at Q(s, t); the edits live in the coordinates (s, t) (section 4). The name "square map" avoids a clash with the existing `Chart` of `pm-geometry`, a different concept (a separable map of a parameter plane for triangulation).

**Rule: the sides of the net lie on the sides of the Face where the Face has four and the map of the square onto them does not fold (the held Edges then run along lines of the grid); otherwise the net covers the region of the Face in its parameter plane and the Face stays trimmed by its Edges.**

- **Sides map:** the Face has four sides by the rule of SubD From Faces ([From Faces: corners, sides and neighbours](subd.md#from-faces-corners-sides-and-neighbours)), the Edges of each side continue each other tangentially (a net is smooth along its sides and follows no kink; with one, the box map), and `shrink` is on. Q is the Coons map of the four sides in the parameter plane (the linear blends of opposite sides minus the bilinear blend of the corners), the formula of From Faces (one implementation, section 8). Each side is parametrized by the parameters of its Lanes' PCurves, each Lane affinely onto its share of [0, 1], the shares in proportion to the lengths of the Edges; so every side's PCurve in the new parameter plane is a segment of a line of the grid, exactly, at the same parameter as its Edge. The first direction of the net runs along the side that contains the `direction` Edge, in the sense of the Loop, from the start of that side; the second from that side to the opposite one. In the sense of the Loop the Face lies to the left of the first direction seen from its outward normal, so the second direction runs into the Face and S_s × S_t is the outward normal: the rebuilt Face faces along its new Surface whichever way the input faced. The sense is that of the Loop and not that of the `direction` Edge's curve, so that every first direction the kernel chooses is reproduced by naming any Edge of its side. Outside [0, 1]² (with `extend` > 0) each side's PCurve is continued along the line of its end tangent, and the Coons formula is evaluated with the continued sides. Four sides that bend into each other make this map fold. It is taken where its Jacobian determinant has, at every sample of the fit (step 4), the sign of the signed area of the four corners in the parameter plane: `classify(det, PARAMETER_RESOLUTION · A)`, with A the area of the box of the Face in the parameter plane, gives that sign. Where a sample gives `Within` or the other sign, the Face gets the box map.
- **Box map:** every other Face, and every Face with `shrink` off. Q is affine: the smallest rectangle containing the region of the Face (the boxes of its Lanes' PCurves) in an orientation, with `shrink` on; the domain of the Surface with `shrink` off, in each direction where the domain is bounded (the box of the Face where it is not). The orientation is the chord of the `direction` Edge's PCurve, or the u axis of the parameter plane without a `direction`. The PCurves of the Face are carried into the new parameter plane by the inverse of Q with `PCurve::affine_image`: a line stays a line and a NURBS curve a NURBS curve, at the same parameter; a circle becomes an ellipse. Where the image has another parameter than the Edge (an ellipse from conjugate diameters starts elsewhere) or no kind represents it (a sinusoid under a map that turns it), the PCurve is fitted as a `Nurbs2` to the image at the parameter of the Edge, to `FIT_ACCURACY` over the speed of the new Surface there, and what the fit is off enters the tolerance of the Edge.
- **Tube map** (open point 4): two ring Loops on a periodic Surface (the side of a hole, a zone of a sphere); `face_sides` gives ring, seam, ring, seam. Q is the sides map with the net periodic around (the knots of `KnotVector::new(.., periodic: true)`); the rings are the held sides.

The square map exists only where the input Surface is defined and regular over the whole domain of the net. A pole within it (the apex of a cone, a pole of a sphere) fails with `NoChart { face, reason: Pole }`; a region that winds around a periodic Surface without being a tube fails with `NoChart { face, reason: Wraps }`; a domain beyond the regular range of the Surface (its extension by the rule of [nurbs-extension.md](nurbs-extension.md)) fails with `NoChart { face, reason: OutsideSurface }`.

**Default direction.** Without a `direction` Edge, the sides map takes as its first direction the pair of opposite sides along which the parameter u of the input Surface changes more (the sum over the two sides of a pair of the absolute change of u between their corners, compared with `compare_with_tolerance` at the parameter resolution of the Surface), along the side of that pair that comes first in the order of the sides (the first side begins at the first corner after the start of the Loop). `Within` means both pairs serve equally: if the degree and the spans are the same in both directions, either gives the same Surface up to the order of its parameters, and the pair with the first side is taken; if they differ, the feature fails with `DirectionAmbiguous { face }`. As soon as an edit is made, the UI writes the `direction` that was used into the feature (the kernel reports it), so that the frame of the edits never depends on this decision again.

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

### 5. Edits and held Edges: the bound control points

The bound control points of section 1 follow from the knots of the net and the PCurves of the held Edges in the square, per Face, once per regeneration of the net (not per drag, section [Costs](#costs)). No system is solved, and no rank is decided.

- **An Edge along a line of the grid** (a held side of a sides map without extension, or an inner knot line). The basis function of control point (i, j) is the product of a function across the line and one along it. Across: a function with the line inside its support binds; a function whose support begins or ends at the line, with the knot of the line μ times among its own knots, vanishes on the line together with its derivatives up to the order p − μ, and binds if p − μ < k. Along: the function binds where its support meets the range of the Edge on the line (the open support against the closed range, by `compare_parameters`, `Within` meeting). At a side of a clamped net this binds rows 0 to k over the span of the Edge.
- **An Edge through spans** (box map, or any map with extension). Every control point whose basis function has a span the PCurve of the Edge passes in its support is bound.
- **Which spans a PCurve passes** follows from its crossings with the knot lines (`compare_parameters`, three-valued). A PCurve within the parameter resolution of a knot line over its whole range is an Edge along that line. A crossing or a touch that is `Within` counts for the spans on both sides: a control point bound without need still holds the Edge, so the noise is taken to the side that binds.

The share of an entry that is kept, |Π_V(D_e)| / |D_e| over its nodes, is reported per entry; it is information, not a decision.

### 6. Sewing back: what changes in the Body

**Rule: the Face keeps its Loops, Lanes, Edges and Vertices. Its Surface is replaced; its PCurves are carried by the square map; held Edges keep their curves and get the tolerance their gap needs; free Edges become curves on the new Surface; every other Face, Edge and Vertex of the Body is untouched except for tolerances of the Vertices of the Face.**

| Object | What happens |
|---|---|
| Face | `FaceMut::set_surface` with the new `NurbsSurface` (built by `NurbsSurface::new`, which refuses a Surface that is not regular: a fold, section 7) |
| Lane of the Face | `LaneMut::set_pcurve` with its PCurve carried by the inverse of Q: a line of the grid on a sides map, the affine image on a box map (`PCurve::affine_image`, or the fit of section 3); the same parameter as its Edge in both cases |
| held Edge | keeps its curve and its other Lanes; tolerance (`EdgeMut::set_tol`) = the largest deviation over all its Lanes, measured as the full check measures it (the deviation of `DeepCheckError::EdgeOffTolerance`); it must stay below what the Edge bears (section 7, "Position"), otherwise section 6a decides; the `smooth` flag is set by the tangency rule on the result, and where the angle needs a larger tolerance for it than the gap, the Edge gets that one if it bears it (section 7, "Accepted is not smooth") |
| free Edge | its curve becomes the curve of its PCurve on the new Surface (`Curve::Surface`, exact, gap zero); set with `EdgeMut::set_curve`, whose contract today takes only the same curve with more of it and is widened to any curve at the same parameter whose Lanes the caller sets with it |
| Vertex | where a held Edge ends: stays, its tolerance raised to cover the ends of the curves of its Edges and Lanes (`VertexMut::raise_tol`); where only free Edges meet: moves to the point of the new Surface at its corner of Q (`VertexMut::set_point`, new) |

Several rebuilt Faces are replaced together, after all their nets are solved from the same input World.

### 6a. A Face whose net does not reach an Edge

**Rule: where the base net B of a Face leaves an Edge that the Face shares with another one by more than the Edges there bear (`MAX_LOCAL_TOL`, or a tenth of the length of a shorter one: section 7, "Position"), the Face comes off its Body along all its Edges, as Unknit takes it off, and the feature succeeds with the warning `TakenOff`. The net is the one asked for; B alone decides, never the edits.**

So a Freeform always gives the net the user asked for: in the Body where the Body can take it, beside it where not.

| Case | What happens |
|---|---|
| one Edge missed, the others met | the whole Face comes off, not only along that Edge: a Face that hangs by some of its Edges is neither joined nor free. The warning names the Edge whose gap is the largest multiple of what it may be, with both numbers |
| a gap below `MAX_LOCAL_TOL` that a short Edge does not bear, the missed one or one that ends in a Vertex of it, also of a Face beside | the Face comes off as for a larger gap: in the Body the full check would refuse that Edge. With spans by a tolerance the spans grow first, as for every gap |
| an angle that a short Edge does not bear | no gap: the Face stays and the Edge is not smooth (section 7, "Accepted is not smooth") |
| a Face of a solid | the Body left behind is an open sheet with its name; the Face is the sheet `Body()` of the feature |
| a Face of a sheet | the same; a sheet that falls apart without the Face becomes several, as with Unknit |
| only open Edges missed, e.g. the only Face of its Body | there is nothing to come off from. Such an Edge goes with the net like a free one and is reported with its gap (warning `ContinuityMissed`, G0); the Edges that are met stay held |
| several Faces, some of whose nets reach their Edges | the others come off, each for its own misses. A Face whose own net meets every Edge stays, also where its neighbour comes off beside it: it keeps the Edge between them |
| two rebuilt Faces at the Edge that is missed | the one whose net leaves it comes off; both where both do, each as a sheet of its own, also where they would still meet at another Edge. So what happens to a Face does not depend on the others in the list |
| spans by numbers | the Face comes off with the net of these numbers |
| spans by a tolerance | the spans grow first. Where no number of spans brings the Edge near enough, or only nets with unordered rows would, the Face is released, and the search begins anew without it being held anywhere: it gets the fewest spans that lie within the tolerance and are ordered, not the most that were tried for the Edge |
| a missed Edge that is a seam (both its Lanes in the same Face), no shared Edge missed | the Face cannot come off itself: `EdgeOff { edge, gap, most }` |
| a seam of a Face that comes off at another Edge | goes with the net like every Edge of it, but stays closed: the control points that decide how the Face continues itself there stay bound, and the gap between its two sides is its tolerance, `EdgeOff { edge, gap, most }` where the seam does not bear it |
| a net that folds, a Face that crosses another one of its Body, no square map, a continuity or a corner that a tolerance cannot meet | fails as before. The crossings are looked for in the Body the Face came off |

**Cut or taken off.** Where the option `split` is on, a Face can also be split at the jumps of its sides ([section](#held-sides-whose-curvature-jumps)). The split comes before taking off, because it keeps the Face in its Body and every Edge joined. Taking off is the last step, for what neither a net nor a cut holds. The first step that answers decides:

1. the net of the space asked, with a tolerance after its spans have grown;
2. with the option on, and only where no number of spans up to `FREEFORM_MAX_SPANS` meets the held sides by a fit along them: the cuts, with a net for every piece;
3. the whole Face, without cuts, comes off with one net.

Step 2 holds for a Face as a whole: its pieces hold every Edge they share, those of the Face and the cuts, and never come off. Where one of them cannot, the Rebuild begins again with this Face whole, the other Faces cut as before.

| Case | What happens |
|---|---|
| the option is off | step 3 follows step 1 |
| no number of spans meets the sides by the fit along them, but the net at the nearest number holds them, measured on the finished Face | with the option on the Face is cut, without it the net stays. This is a narrow border, as the fit compares points at the same share and the Face is measured by its distance; the nets there have nearly the most spans (on a fill over lines and arcs 324 control points in one net against 48 + 72 in two pieces), which is what the option is to spare |
| numbers of spans that miss an Edge which more spans would meet | no cut: the sides can be followed, only not by the net asked for. The Face comes off with that net |
| sides that jump in both directions, so that cuts would cross | the Face comes off. The warning gives that as the reason (`TakenOff { jumps_both_ways }`), as the user can still split the Face by hand |
| an Edge of the Face is brought to a target, or a condition frees it | a Face with a target is not cut: the side to follow is that of the target, not its own, and it goes with the net. A free side is not held and asks for no cut |
| no cut is possible for another reason: a strip that would be too narrow, a second cut that would end in the same Edge, a missed side without a jump | the Face comes off |
| a piece misses a held Edge all the same, or fails for a reason that lies on a cut or in its shape | the cuts are undone and the whole Face is rebuilt as in step 3: it comes off with the gap of its own net, or fails with what is wrong with the whole Face. Never a part of the pieces: a Face partly joined is what the first row of the table above excludes, and one net is what the user can go on shaping |
| a piece that fails for another reason | the feature fails with it, and names the Face or the Edge as they were before the cuts; never by taking off |
| an order (G1 to G3) that a piece cannot hold while its Edges are in position | the Face stays cut. The order missed is shown at the Edge as it was before the cuts, as for a whole Face (below) |
| entries, layer or strokes on a Face that is cut | refused with `EditsOnPieces`, not taken off. Whether a Face is cut is decided by the sides and B, without the edits, as taking off is; were an edit to choose between the two, the first drag would turn three joined Faces into one loose sheet. Who wants to shape the Face turns the option off: then it comes off and every control point is free. The page says so, and its nets take no pick |

**Position or order.** A net can fail an Edge in two ways, and each has one answer. The position decides whether a Face is in its Body; an order (G1 to G3) never does:

| The net asked for | The Edges in position | Answer |
|---|---|---|
| is not there: the base net folds, no net sought is ordered or within the tolerance, or the Face crosses its Body; with a lower order at one Edge it is there | not asked | refused with that Edge and its order (`EdgeFolds`, `EndsDiffer`); the Face stays where it was |
| is not there with any order | not asked | refused with what fails (`Folds`, `NetNotOrdered`, `ToleranceNotReached`, `Crosses`) |
| is there | every shared one held | the Face stays. An order that is missed is shown at its Edge; within a tolerance it is refused (`ContinuityMissed`, or `EndsDiffer` where the ends rule it out) |
| is there | a shared one missed, whatever the orders | the Face comes off, and the warning names that Edge and its gap. The orders missed at the other Edges are shown there as before |

The two never claim the same case, because the position is fitted before the orders (section 1): how far a net of given spans misses an Edge is the same with every order. More spans do not turn an order into a miss of position either. What an order moves in the rows beside its Edge falls with the square of the span or faster, and the distance of the rows only with the span itself, so a net that is ordered with few spans is ordered with more.

**Conditions.** They stay in the feature and say what the net aims at: B is fitted to them whether the Face comes off or not, tension, fullness and targets included. What each Edge misses is measured on the finished sheet against the Face it came apart from, as at a target: the gap first, and where the Edge bears that (at a target: where it is within `MAX_LOCAL_TOL`) the orders of the condition. The page shows it per Edge. The default of an Edge is that of the input, so a shared Edge is never offered `Free`.

**Edges and names.** Every Edge of the Face that came off becomes the curve of its PCurve on the new Surface, and its Vertices the corners of the net, without a gap. The Face, the Edges and the Vertices keep the names later features use, with the rules of Unknit ([surface-features.md](surface-features.md#unknit)): a reference to an Edge from before finds both Edges it became. When a changed parameter lets the net hold its Edges again, the Face is back in its Body with the names it had, and the warning is gone; a later feature that names it goes on in both cases.

**Control points.** None is bound once the Face is off, except those that decide how it continues itself across a seam, which keep the sheet closed there. A binding protects the joint of a Body, and there is none; bound rows would leave a light net, whose control points nearly all lie at its Edges, with nothing to move. The user sees at each Edge what a move costs.

**A drag never flips between the two states.** B depends on the space, the conditions, the joints and the softness, not on entries, layer and strokes. While the Face is held, these move no control point that a held Edge binds, so S is B along every held Edge and holds where B does. While it is off, they may move an Edge back onto its neighbour, and the Face still does not join: otherwise the control points at that Edge would become bound in the middle of the drag, spring back to B, and the Edge would be off again.

**A layer across a change of state.** Displacements of control points at the Edges, made while the Face was off, stay in the feature when the net holds again, but move nothing there. They act again when the Face comes off again. The next stroke on the held Face folds the layer anew and drops them.

### 7. What is accepted

**Rule: a result is accepted when every Edge bears the gaps of the held Edges (those of a Face that came off are not held, section 6a), the new Surface is regular, and the rebuilt Face crosses no other Face of its Body; where the spans are sought by a tolerance, also only when every held Edge meets its order within the limits of a joint (below) outside the reliefs of section 2. Otherwise the feature fails, with the Edge, the entry or the Face where it misses. With given spans the net is the one the user asked for: what a held Edge misses of its order is reported at the Edge and the feature succeeds with a warning ([class-a-surfacing.md](class-a-surfacing.md), principle 4).**

- **Position:** the tolerance of the Edge, section 6. An Edge bears a tolerance of at most `MAX_LOCAL_TOL` (0.001 mm) and of at most a tenth of its length (`MIN_FEATURE_FACTOR`), which is the minimum size the full check asks of an Edge for the largest tolerance of itself and its Vertices. So the limit is the smaller one for Edges shorter than 0.01 mm: an Edge of 0.0036 mm bears 0.00036 mm. An Edge of another Face that ends in a Vertex of the rebuilt one counts too, since it has the tolerance of that Vertex. In the mode `Tolerance` the spans grow until every Edge bears its gaps.
- **G1 to G3:** measured as Evaluate › Continuity measures them (`JointSide` in `pm-geometry`, sampled by `continuity` in `pm-analysis`), and accepted within `JOINT_LIMITS`: 0.01° between the normals, 0.5 % of the curvature, 1 % of its rate, each a tenth of the tolerance that check starts with. Missed: with a tolerance the search fails with `ContinuityMissed { edge, order, measured }`; with given spans the same values are the warning `ContinuityMissed` and stand in the report of the Edge. An Edge that meets the kernel's own rule (`missed_continuity`) is accepted too, also where that rule is the wider one (two Faces a few millimetres wide).
- **Accepted is not smooth.** The World stores an Edge as smooth only by the tangency rule of the kernel, which every later Feature relies on: the angle times the diagonal of the two Faces at most the tolerance of the Edge. That tolerance has one of two reasons: the gap between the Edge and its Faces, or, for an Edge held to G1 or more, how far the Faces part by their angle over their size, where that is more than the gap, no more than the Edge bears, and makes the Edge smooth. It is raised to what the rule needs and no further, and an Edge that would not be smooth keeps the tolerance of its gap. So an Edge is smooth up to 0.0006° between Faces 100 mm wide, whatever its gap. What is accepted between that and the limit is an Edge that is not smooth; the report names the orders it misses and by how much (`FreeformEdge.missed`), and the page says so below its Edges.
- **Folds:** `NurbsSurface::new` proves the Surface regular. If the base net B is not, `Folds { face, entry: None }`; if B is and S is not, the entries are added in the order of the list until the sum is not regular, and that entry is named: `Folds { face, entry: Some(k) }`.
- **Crossings:** the rebuilt Face against every other Face of its Body, including the Faces that share an Edge or a Vertex with it, away from what they share: `Crosses { face, other }`. `FaceAlgorithmsBodyRef::crossing_faces` skips the pairs that share an Edge or a Vertex today; it must be extended (section [Algorithm](#algorithm)).
- **Spans by tolerance:** in the mode `Tolerance`, the deviation of B from the input Face (section 1) is at most the tolerance; `compare_with_tolerance(deviation, tolerance, LINEAR_RESOLUTION)`: `Less` and `Within` meet it (the request is not resolved finer than the linear resolution), `Greater` asks for more spans. The net must also be ordered (section [Spans by tolerance](#spans-by-tolerance)), which fails the feature with `NetNotOrdered` where no count up to `FREEFORM_MAX_SPANS` gives both: a net whose control points run to and fro is taken only from a user who asks for its spans. In the mode `Fixed` the deviation is reported, never a failure: the net is what the user asked for.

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
| 2a | one Face, four sides that bend into each other (the map of the square onto them folds) | box map | 3 |
| 3 | a side of several Edges (smooth joints along a side) | one side of the net; each Edge held with its own condition; where the condition changes at a Vertex on the side, the Vertex rule | 2, 3 |
| 4 | three, five or more corners; or `shrink` off | box map; the held Edges pass through spans and bind them; the Face stays trimmed | 3 |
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
| 20 | too few rows or too low a degree across for the order asked | the conditions are met as far as the net allows; given spans are taken with the warning `ContinuityMissed`, a search fails with the error of that name; the UI names the rows and the degree the order needs (k + 1 rows at each side, degree ≥ k across) as a hint | 7 |
| 20a | the held sides that meet at an end of an Edge held to G1 or more span another tangent plane there than the Edge asks for | without the relief of case 19 no number of spans cures it: with a tolerance the feature fails with `CornerOffTangent { edge, angle }` before the search begins, with given spans the warning of that name takes the place of `ContinuityMissed`. Of several Edges the one with the largest angle is named. Only where the angle is beyond the limit of section 7, so that no Edge that would be accepted is refused | 7 |
| 21 | several Faces, not adjacent | each Face on its own | 1 |
| 22 | an edit on nodes that no held Edge binds | taken exactly | 1 |
| 23 | an edit on bound rows of a held side | the bound part dropped, the rest exactly; share kept reported | 1, 5 |
| 24 | an edit on control points of spans that a held Edge passes | they are bound and stay; the rest exactly; share kept reported | 1, 5 |
| 24a | an edit on a net all of whose control points are bound (few spans on a trimmed Face) | nothing moves; share kept 0; warning `EditsBound { entry }` | 1, 5 |
| 25 | a falloff reaching past the net | only the nodes of the net; the weights are not renormalized | 4 |
| 26 | symmetric entry, Face symmetric to the plane | mirrored by σ; nodes on the mirror line take the symmetric part | 4 |
| 27 | symmetric entry, Face not symmetric in this net | `NotSymmetric { entry }` | 4 |
| 28 | entry in the space of the current net | identity: the nodes move by the offset times the falloff | 4 |
| 29 | entry in another space that the current one contains (degree raised, spans multiplied) | refined exactly | 4 |
| 30 | entry in a space the current one does not contain | least squares; warning `EditsReplaced { entry }` | 4 |
| 31 | a node of an entry outside its own space | `ParameterError::EntryPointOutside { entry, point }` | definition |
| 32 | edits that fold the net | `Folds { face, entry }` | 7 |
| 33 | a rebuilt Face that crosses another Face of the Body (also a neighbour away from their Edge) | `Crosses { face, other }` | 7 |
| 34 | edits on several Faces | `ParameterError::EditsNeedOneFace { count }` | definition |
| 35 | `extend` > 0 on a sides map | the sides lie inside spans of the extended net; a held side binds every control point of the spans it passes | 3, 5 |
| 36 | spans by tolerance | the uniform spans of the net with the fewest control points that lies within it and whose rows of control points are ordered; `ToleranceNotReached { face, deviation }` at `FREEFORM_MAX_SPANS` | 7 |
| 36a | spans by tolerance, nets within it, none of them ordered up to `FREEFORM_MAX_SPANS` | `NetNotOrdered { face, deviation }` with the distance of the nearest net that is ordered, the tolerance that has one; never a net that is not ordered | 7 |
| 37 | fixed spans | the net as asked; deviation reported | 7 |
| 37a | a net all of whose control points are bound by held Edges, with entries or without | accepted: the Face is rebuilt; warning `NetBound { face }`, since no control point is left to move | 1, 5 |
| 38 | a held Edge farther from the new Face than it bears: `MAX_LOCAL_TOL`, or a tenth of the length of a shorter Edge there | the Face comes off its Body, warning `TakenOff { face, edge, gap, most }` with the Edge whose gap is the largest multiple of what it may be; an open Edge goes with the net instead; in the mode `Tolerance` the spans along that Edge grow first (open point 3) | 6a |
| 39 | `direction` not an Edge of the Face | `DirectionNotOnFace { edge }` | 3 |
| 40 | no `direction`, both pairs of sides equal, degree or spans differ per direction | `DirectionAmbiguous { face }` | 3 |
| 41 | upstream change of the Face's shape | rebuilt; fixed spans keep the net; a tolerance chooses the spans of a Face again as long as nothing on it is shaped, and keeps those of its first entry, layer or stroke from then on; edits applied in the square, frames from the new B | 4 |
| 42 | upstream change of the number of sides (the map changes kind) | edits keep their square coordinates in the new map; warning `EditsReplaced` for each entry | 3, 4 |
| 43 | a chosen Face lost upstream | the reference fails as every reference of the kernel does (`FeatureError` of the resolution) | definition |
| 44 | a condition on an Edge of no chosen Face | ignored, warning `ConditionUnused { edge }` | definition |

## Feature definition

### Parameters

| Parameter | Type and unit | Range | Default | Meaning |
|---|---|---|---|---|
| `faces` | Face references | ≥ 1; exactly 1 if `edits` is not empty | | the Faces rebuilt, each on its own |
| `degree` | [u, v], integers | 1 to `MAX_NURBS_DEGREE` (11) | [5, 5] (`FREEFORM_DEFAULT_DEGREE`) | degree of the net per direction |
| `spans` | `Fixed { u, v }` or `Tolerance { mm }` | spans 1 to `FREEFORM_MAX_SPANS`; tolerance ≥ `LINEAR_RESOLUTION` | `Tolerance { 0.01 }` (`FREEFORM_DEFAULT_TOLERANCE` of the page) for a new feature; a part stored with two numbers keeps them | uniform spans of the net, or as many as the tolerance needs |
| `direction` | optional Edge reference | an Edge of the Face | none | the first direction of the net (section 3) |
| `extend` | fraction of the side of the square, per side | ≥ 0 | 0 | the net reaches beyond the Face |
| `shrink` | bool | | on | the net is laid over the Face; off: over the domain of the Surface |
| `edges` | list of (Edge reference, `Free` or G0 to G3) | | empty: the defaults of section 2 | the condition per Edge |
| `edits` | list of entries (section 4) | | empty | the moves of control points |

`FREEFORM_MAX_SPANS` = 50: a net of up to 61 × 61 control points at degree 11, the size whose base fit stays within the budget of section [Costs](#costs) and at which a user still picks control points by hand; the mode `Tolerance` is bounded by the same number, so every net it chooses is one the user could have chosen. `FREEFORM_DEFAULT_DEGREE` = 5 and `FREEFORM_DEFAULT_TOLERANCE` are the defaults of the earlier application, kept so that its files and habits carry over. `FREEFORM_MAX_SPANS` lives with the operation that searches up to it (`pm-operations`), the two defaults with the page, which writes them into a new feature: they are defaults of user parameters, not tolerances of the kernel.

The protocol carries the feature as `FeatureSpec::Freeform` with the fields above (Edge and Face references as every feature references them; the frame of an entry `World`, `Surface` or `Plane(plane reference)`; the condition of an Edge `Option<Continuity>` with `None` for `Free`). The part file stores the same `FeatureSpec::Freeform` with the references of the file (`api`, `form.rs`). The numbers of the feature are `FeatureParameter`s (the tolerance of the spans, `extend`, and per entry the three offsets and the radius), so that each can follow an expression by [variables.md](variables.md).

### References and regeneration

- `faces`: `Need::Many` (`Need::One` when `edits` is not empty), resolved with `ctx.resolve_among` as meowNURBS resolves its pieces. A Face that the upstream features split resolves to its pieces; with edits that is a failure of the resolution (the edits belong to one square).
- `direction`, the Edges of `edges`: Edge references; `direction` must be an Edge of the resolved Face (`DirectionNotOnFace`).
- the planes of `frame` and `symmetric`: plane references as Mirror and the sketches use them (base planes, plane features, planar Faces).
- Regeneration rebuilds from the input World of the feature every time; nothing of an earlier result is reused except through the memo of section [Costs](#costs), which never changes a result.

### Names

Every Face, Edge, Vertex and the Body keep their names, as with Extend Surface. The feature has a token for its kind, `Token::Freeform` (the next free value after `FaceCap`), used for its label, in the trace, and in the name of the one kind of object it creates: the sheet `Body()` of a Face that came off its Body (section 6a).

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
| 4 | places of the input Surface over the domain of the net: per span and direction 4 (p + 1) places, evenly in the square (section 1); places along each held side at the same density per span, with the derivatives of the other side up to the order asked (analytic, `SurfaceDerivatives`), on that Face's own side of the Edge ([meownurbs.md](meownurbs.md), side of the derivatives) | `pm-geometric-algorithms` |
| 5 | the base net B: the conditions met order by order with targets from the pass before (section 2), then the least squares to the places within what the conditions leave free; in the mode `Tolerance`, spans chosen (below) | `pm-geometric-algorithms`, the constrained solver shared with meowNURBS |
| 6 | the bound control points (section 5), the frames of B at the Greville places of every space in use | `pm-geometric-algorithms` |
| F3 | store B, the bound control points, the frames and the carried PCurves in the memo (this is the "prepared fit") | `pm-features` |
| 7 | D: the fields of the enabled entries expressed in the current net and summed in list order (section 4) | `pm-geometric-algorithms` |
| 8 | S = B + Π_V(D); `NurbsSurface::new` (or `new_from` B when only the control points changed: the proof of regularity is redone for the spans whose control points moved) | `pm-geometry` |
| 9 | the Body changed as section 6 says, all rebuilt Faces together | `pm-operations` with the setters of `pm-topology` |
| 10 | acceptance (section 7): gaps, continuity, folds, crossings | `pm-operations`, `pm-analysis`, `pm-face-algorithms` |
| F4 | warnings, and for a preview the view of the net (section [UI](#ui)) | `pm-features`, `pm-api` |

**Spans by tolerance (step 5).** Section [Spans by tolerance](#spans-by-tolerance).

**Solving B (step 5) on a sides map.** The rows next to a held side are fixed by its conditions, order by order, and the rest is the least squares of section 1 within what they leave free.

- **A target of order m is a target for row m.** The derivative of order m across a side of a clamped net at the place x along it is Σ_{j ≤ m} c_{m,j} row_j(x), with c_{m,j} the derivatives of order m of the first basis functions across at the end (from the knots) and row_j(x) the curve of the control points of row j: so a target D_m of order m is a target R_m = (D_m − Σ_{j < m} c_{m,j} row_j) / c_{m,m} for the curve of row m, in mm like every row.
- **Along a side**, at the places of the side (4 (p + 1) per span along it), D_m is the target of section 2 on the Edges whose order is m or more, and the derivative of order m of the pass before elsewhere (on a free or lower Edge of the same side): the part the continuity fixes is set, the rest kept. For m = 0 the pass before is the input Surface at Q.
- **Pass m** (m = 0 to the highest order asked) fits row m of every side that has an Edge of order m or more to R_m, by least squares of a curve over the whole side; the control points that a lower order has fixed (P(i, m) with i < m is column i of the side u = 0, fixed at order i) are held, and a control point that two sides reach first in the same pass (the corner P(m, m)) is one unknown of both, so the four sides of a pass are one least squares. Of the row, the control points bound by an Edge of order m or more (section 5) are kept; the others are left to the least squares of the rest. Then every control point not kept so far is fitted to the places of the square (section 1): that is the net of pass m, the pass before of pass m + 1, and the last pass's net is B. Position never gives way: the corners are fixed in pass 0 by the rows of position of both their sides.
- **The least squares of the rest** has the normal matrix of a tensor product restricted to the free control points: entry G_u(i, k) · G_v(j, l) for the free (i, j) and (k, l), G the Gram matrices of the bases of the two directions at their places, and the right-hand side G_uᵀ F G_v less the share of the fixed control points; banded in the order of the control points (half bandwidth p_u · n_v + p_v), one Cholesky for the three coordinates. Where the free control points form a rectangle (every side held over its whole length or not at all) the solve separates into a fit of every line of places along u, then of every column along v, each with banded normal equations (bandwidth p + 1): the optimization of the general solve, tested against it.

The general case (held Edges through spans) is the constrained least squares of the solver shared with meowNURBS (open point 1).

**Carrying the PCurves (step 9).** On a sides map every Lane of the Face becomes a segment of a grid line (`PCurve` of a `Line2` whose direction has the length that keeps the parameter of the Edge), parametrized affinely as section 3 says. On a box map each PCurve is mapped by the inverse of the affine Q (`PCurve::affine_image`, or the fit of section 3). No projection of curves onto the new Surface is needed; the gaps are measured afterwards.

### Spans by tolerance

**Rule: of all nets with equal spans per direction that lie within the tolerance and whose rows of control points are ordered, the one with the fewest control points; of nets with as many, the one with fewer spans along u.** The spans of a direction are equal, so no interval is narrower than the one beside it: every interval holds places enough to determine the spline in it, and the control points stand evenly. A looser tolerance only adds nets to choose from, so it never gives more control points.

**What an ordered net is.** The distance alone does not decide the count. A Face that one span meets to a third of the tolerance can have control points that turn to and fro by far more than the Face does, because a sharp bend inside a span is made by control points that overshoot. The measure is the whole turning of a row of control points less the whole turning of the Surface along it (`NurbsSurface::net_order`, `NetOrder::excess`): a net that follows its Surface turns as much as the Surface, and every step to and fro adds its angle twice. A direction is ordered when the excess of its worst row is at most `ORDERED_EXCESS` = 15° (`pm-geometry`): nets with 11° to 12° still follow their Surface to the eye, one with 19° shows a kink. The fairing of meowNURBS judges its nets by the same measure and the same bound.

| Face | Spans u × v | Distance in mm | Excess along u / v |
|---|---|---|---|
| a fill with a strip straight along u and a bend along v | 6 × 1 | 0.0036 | 1° / 44° |
| | 6 × 2 | 0.0036 | 1° / 19° |
| | 6 × 3 | 0.0036 | 1° / 16° |
| | 6 × 4 | 0.0036 | 1° / 11° |
| | 6 × 5 | 0.0036 | 1° / 7° |
| a fill of 31 × 24 control points | 1 × 1 | 0.127 | 179° / 95° |
| | 8 × 4 (13 × 9 control points) | 0.0057 | 6° / 7° |

**The search** (`NetSearch`, `pm-geometric-algorithms`):

1. **Start: each direction alone.** A net that nothing holds is the fit of the Surface along u followed by the fit along v, so each direction needs at least the spans that the lines of the Surface along it need. `fewest_spans` fits 13 lines per direction with one span, two, three and so on, at the places at which the net of that count is fitted, until all of them are within the tolerance and ordered. A line that is a held side has the tolerance of its Edge (`MAX_LOCAL_TOL`).
2. **Whole nets from there on.** The two directions are not independent. With held sides the net is not the product of two fits: the rows at a side are those of the Edge and of its continuity, and the rows between make up for them. The errors of the two directions add up. And the order of the rows along v depends on the spans along u: with few of them, the rows between the sides lie off the Surface and magnify what it does; a strip straight along u needed 8 spans along v at 4 along u, but only 4 at 6. So whole nets are fitted:
   - Both counts grow together, in the proportion of the start, by doubling and halving (`passing_count`), until a net lies within the tolerance, then on until it is ordered too. Where no net up to `FREEFORM_MAX_SPANS` is both, the search fails and says how near an ordered net comes: of the nets it tried, and of those with fewer spans than the start, which it then tries one by one until one is ordered.
   - Then, per count along u from the start, the net with the most spans along v that still has fewer control points than the best so far is tried, and the one with a span less; where one passes, its spans along v are halved down to the fewest that pass. This ends where even the fewest spans along v give too many control points. Where the first net passes, it is the only one.
3. **The Edges on the finished Face.** Where the acceptance (section 7) finds an Edge too far off, the direction along it grows. Where an Edge misses its continuity, the direction along it grows alone, then the one across it alone as far as that gives fewer control points; only where neither is enough do both grow together, and then each goes back alone as far as the Edge allows. Mostly the direction along decides: the tangent of the row that follows the Edge parts from the tangent of the Edge, and with it the tangent plane tilts. Across matters because the continuity at the corner of an Edge is that of the rows across it, which the neighbouring sides fix (section [State of the implementation](#state-of-the-implementation), "Measured on the sides map"). Every one of these searches doubles the counts until the Edge holds and halves back to the first that does (`passing_count`, the search of the rebuild of a curve). A search that may only take so many control points tries the most spans within them first: a direction that does not help with them is not followed. Edges at fault are cured one after the other, the worst first; a try that cures its Edge counts also where another Edge is still at fault, so that no direction grows for an Edge it does not serve. No net is fitted twice. The nets of both Faces of a shared Edge grow together.
4. **The price of a smooth Edge.** Where the accepted nets leave an Edge that is not smooth by the kernel's rule, the same search looks for nets that make more of the Edges smooth, with at most 150 % of the control points (`SMOOTH_POINTS_PERCENT`). Where there are none, the nets with fewer control points stay and the angle is told. On two lofts that the limits accept with 102 and 126 control points, the smooth nets have 126 and 186. The rule against the tolerance of the gap alone, 10⁻⁵ mm there, needed 282 and 294 for the same Edges: the angle had to be a hundredth of what an Edge may hold.

**The Face is read once.** Every net of the search is a fit to the same points of the Face, seen through the square map, each net at places of its own. A point can be costly: on a loft along guides a net of 39 × 4 spans took 0.2 s, almost all of it for its 83,000 points, and the search fits some 40 nets. So the points come from a lattice (`SquareLattice`, `pm-geometric-algorithms`): the square is divided into cells, which end where a side goes from one Edge to the next, and in each cell the Face is the polynomial of degree 8 per direction through its points at the Chebyshev places. Cells are halved until the last two coefficients of every line of points are within `FIT_ACCURACY` (10⁻⁶ mm). Where that takes more than 2¹⁶ points, the nets are fitted to the Surface as before. The accuracy of the lattice is an estimate, so the net that is found is fitted once more to the Surface itself and accepted as such; if it fails there, the search runs again on the Surface. With given spans there is no search and no lattice.

What is exact and what is not: with a span less than step 1 finds, one of the 13 lines is off by more than the tolerance or its control points swing. The net found is within the tolerance and ordered. That no net with fewer control points passes holds as far as more spans along v pass wherever fewer do; the search tries two neighbouring counts because a Face with a joint in its middle is met better by even counts than by odd ones. In steps 3 and 4 the predecessor of the count found does not hold; since holding need not grow with the count, fewer might, and where the control points are bounded, fewer than the most allowed might help where the most do not.

An Edge that no count up to `FREEFORM_MAX_SPANS` meets, even as a line on its own, takes the Face off at once, and the search begins anew without the Face being held (section 6a, and [Held sides whose curvature jumps](#held-sides-whose-curvature-jumps)).

**What is shaped keeps the counts.** An entry, a layer and a stroke name control points of one net. If the counts were chosen again after an upstream change, the net under the entry would change with a bend that has nothing to do with it, the entry would be applied approximately, and a control point the user placed would lie elsewhere. So a Face with an entry, a layer or a stroke, enabled or not, keeps the space the first of them was made on (`FreeformParameters::net_space`, `FreeformSpace::kept_by`), each Face for itself, and the deviation of the net is reported, not enforced, as with fixed spans. On a Face without them nothing of the user's hangs on the net, and the counts are chosen again. The search is made on the plain net, without targets, tension, fullness, softness and what is shaped by hand; those are applied to the net it finds.

**The stored form.** `spans` is either the two numbers `[u, v]` or `{ "tolerance": mm }`. A part stored before the mode has the two numbers, reads as `Fixed` and gives the net it gave.

### Held sides whose curvature jumps

A line that runs into an arc is smooth in its tangent, and its curvature jumps from zero to that of the arc. A spline of the kernel has a continuous curvature in its inside: `KnotVector` allows an inner knot at most the multiplicity degree − 2, and offset, intersection and every fit rely on it. So the row of a net along such an Edge can come near it but not have its jump. With uniform spans it does not come within `MAX_LOCAL_TOL`: along the held sides of a fill over lines and arcs (degree 5; a line of 30 mm, an arc of radius 22 and a line of 19 mm opposite an arc of radius 24 and a line) the gap is 0.0026 mm with 20 spans and 0.0012 mm with 50. More spans are no way out: the gap falls with the square of their length but depends on where in its span the jump lies, so it falls unevenly (that side alone, by its length: 0.0021 mm with 50, 0.0010 mm with 60, 0.0013 mm with 64), and nets that dense are no longer edited by hand. The Face comes off its Body there with a warning that names the Edge, or an open Edge follows the net (section 6a), and the Rebuild holds the tolerance of the net.

The knot rule is not loosened. A knot of multiplicity degree − 1 would hold the jump exactly, and every algorithm that reads a second derivative of a Surface would have to know on which side of that line it stands. The Face is split at the jumps instead, with nets that are tangent to each other along the new Edges (`operations/src/freeform_split.rs`).

**When.** The option `split` of the feature is on for a new Rebuild Face, which is to keep the Body, off for a new Freeform, which is to be shaped as one net, and off in a part stored before it. It acts only where, in exactly one direction of the net, no count up to `FREEFORM_MAX_SPANS` meets the held sides (step 1 of the search) and one of these sides jumps at a Vertex: by a curvature that takes the curve more than `MAX_LOCAL_TOL` from its continuation over the shorter of the two Edges. A Face that one net can follow is never split. The Face needs four sides on which every one of its Edges lies.

| Case | What happens |
|---|---|
| a jump on one of two opposite sides | a cut from its Vertex to the other side, whose Edge gets a Vertex there |
| a jump on each, at most a quarter of the side apart | one cut from Vertex to Vertex; of all pairs in the order of both sides the most, of those the nearest |
| jumps left over beside pairs | a cut each, to the place on the other side that divides it between the neighbouring pairs as the jump divides its own; so no two cuts cross |
| a cut that would end within 1 % of the side of a Vertex (half the shortest span) | it ends in that Vertex |
| a strip between two cuts, or a cut and a corner, that is not wider than a twentieth of the Face (`NARROWEST_STRIP`; measured at its shorter extent, along the cuts or across them) | a cut is left out: at a corner the one beside it, of two cuts the one with the smaller jump of the curvature, of equal ones the one at the Vertex with the smaller ID. The others are placed again without its jumps, until no strip is narrow. The piece that keeps such a jump follows it with more spans, or the whole Face comes off (section 6a) |
| jumps in both directions, neither of which is met | no split: the nets of cuts that cross would have to meet in a point. The Face comes off, and the warning says why |
| two Faces of one Rebuild whose cuts would end inside one common Edge | the later one stays whole and comes off |
| entries on a Face that is split | `EditsOnPieces`: an entry names the control points of one net, and which piece it means is not part of it yet |
| the pieces fail for a reason that lies on a cut or in the shape of a piece | the Face is rebuilt whole (section 6a); every other failure names the Face or the Edge before the cuts |

**The curve of a cut** is the image of a straight line of the square under the sides map, fitted in the parameter plane. It lies inside the Face wherever the map does not fold. It starts and ends on the sides themselves: two sides meet at a corner within the tolerance of its Vertex only, and by a share of that gap the map parts from a side; what it is off at the ends of the cut is taken out evenly along it.

**The common tangent plane.** The fill is a spline too, so its own border only comes near the held sides, and beside a jump it does so in short waves: 0.0002 mm in position, but 0.0010 to 0.0016 rad in the normal. The held sides are exact, so at the end of a cut they span another tangent plane than the fill has there, and a net that follows the sides cannot be tangent to the fill at that corner, with any number of spans (case 20a). The two nets beside the cut can still be tangent to each other, since a line and an arc that run into each other have one tangent. Their common target is a field of planes along the cut (`SmoothPlanes`): those of the fill, turned about the cut at both ends by the angle that takes them into the plane of the sides (`FreeformInput::corner_turns`) and between them by an angle that changes evenly, and then smoothed to the degree 5 over the whole cut. The planes of the fill itself wave along the cut as they do beside its border, and a net that follows the waves takes spans for them: on the fill below 279 control points and up to 0.0099 mm from the Face, against 253 and 0.0068 mm with the smooth field. The cut is then a held Edge of order G1 like any other: the two nets are accepted where they meet within the limits of a joint (0.01°, section 7), and they take the spans that make the Edge smooth by the kernel's rule where those cost at most half as many control points again (`SMOOTH_POINTS_PERCENT`, [section](#spans-by-tolerance)). Where no count up to `FREEFORM_MAX_SPANS` brings the two nets within 0.01°, the cut stays a sharp Edge instead of a failure, and the page shows it with its angle.

**Why no narrow strips.** A strip has at least six rows of control points across it. At a twentieth of the Face they lie as near to each other as those of one net with 20 spans, which is what a single net took for such a side (17 to 21 in the table below). A narrower strip crowds the control points more than the net it is to spare; on a report with a jump 3 % before the corner, one cut at the other jump and 1 + 4 spans give 165 control points without it.

**The curvature jumps across a cut** where the sides jump, by as much as they do, and by less between its ends: two nets with one curvature there could follow the sides no better than one.

**Names.** The pieces lead back to the name of the Face and the parts of a divided Edge to that of the Edge, as after a Split Line; the Face beside a divided Edge keeps its name and its Surface. A cut is named after the Face and the Vertices it runs from.

**What a knot rule could do instead**, measured on two fills of reports, on one of their sides alone that nothing holds, to 0.01 mm. The spans it needs, by where the knots stand:

| | a side with jumps at 0.45 and 0.97, opposite one arc | a side with jumps at 0.36 and 0.78, opposite one with a jump at 0.70 |
|---|---|---|
| equal spans | 17 (21 until the rows of the net are ordered) | 21 (23) |
| a simple knot at each jump | 17 | 21 |
| a triple knot at each jump, the highest the kernel allows at degree 5 | 10 | 12 |
| knots placed freely | 6, from 0.02 to 0.40 long | 12 |
| the Face cut at the jumps | 1 + 1 + 1 | 1 + 1 + 1 + 1 |

A knot at the jump alone gives nothing: the curvature stays continuous there. Every rule that gains something puts short spans beside the jumps, and with them the crowded rows that the split avoids. For a side that nothing holds the 17 to 21 spans stay: the split acts only where no net meets a held side.

The other way, small spans beside the jumps, is rejected, because control points that lie up to 14 times nearer to each other than elsewhere cannot be edited by hand. The two in numbers, measured before the split was built:

| | Split the Face at the jump (built) | Small spans beside the jump (rejected) |
|---|---|---|
| What the user gets | several Faces, each with its own even net, and between them new Edges | one Face with one net, whose rows crowd towards every jump |
| The fill above (jumps at two places of one side and one of the other) | 3 Faces with 1 × 2, 1 × 2 and 1 × 8 spans: 42 + 42 + 78 = 162 control points | 34 × 2 spans: 273 control points; about 8 even spans along the side, those at the three jumps halved four times |
| How near the held sides (0.001 mm allowed) | 0.0005 mm | 0.0005 mm |
| How near the Face (0.01 mm asked) | 0.0069 mm | 0.0044 mm |
| Across the new Edges | held in position; the normals part by up to 0.27°, 0.07° and 0.09° in the mean, which may show in reflections | there are none |
| The order of the net | the nets are ordered as every other | the rows do not turn more than the Face, but the control points beside a jump are up to 14 times nearer to each other than elsewhere, through the whole net, also where the opposite side has no jump |
| Moving control points | an entry moves one Face; across a new Edge the two nets hold each other by the continuity of the Edge, so the points beside it are bound | one net to edit, but a point beside a jump moves a very narrow strip |
| Names | the Face gets further pieces and Edges: the feature creates objects, which it does nowhere else, and what refers to the Face finds several | nothing changes |
| Stored part | an entry has to name the piece it belongs to | the spans of a net, and the space of an entry, are no longer two numbers: both need the places of the lines, or the depth of the halving, in their stored form. Two numbers go on to mean uniform spans, so that a stored part tells the two apart by the form |
| Another algorithm | the split along the lines that join a jump with its counterpart, or with the same share, on the opposite side; what holds two rebuilt Faces together at their Edge exists (section 2) | the halving in `NetSpace`, in `freeform_places` and in the refinement of an entry |

The nets of the split in this table are those of a Surface Sketch with two lines on the fill, a Split Line and a Rebuild of the three pieces with the new Edges set to G0. The net with small spans is that of a prototype beside the kernel, a least-squares fit per direction with exact ends.

**As built, with tangent cuts**, on the same fill (report 213718, lines into arcs of the radii 24 and 22 mm): 3 Faces with 1 × 8, 2 × 8 and 2 × 7 spans, 78 + 91 + 84 = 253 control points, at most 0.0068 mm from the Face. The held Edge that no net met before (0.00113 mm with 50 spans) is met to 0.0001 mm, the side of the Face along the cuts to 0.0006 mm, every other Edge to 0.0002 mm. The jumps of the sides are 1/24 = 0.042 and 1/22 = 0.045 per mm. The curvature across the cuts, in 1/mm:

| | The cut between two jumps | The cut from a jump to a divided Edge |
|---|---|---|
| angle between the nets, largest | 0.0075° | 0.0064° |
| jump of the curvature at an end with a jump of the side | 0.039 and 0.030 | 0.051: the 0.045 of the side, seen across a cut that meets it at 71° instead of 90° (divided by cos² 19°) |
| at the end without one | – | below 0.001 |
| at a tenth of the cut from such an end | 0.007 and 0.008 | 0.009 |
| between | at most 0.004 | at most 0.003 |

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
| `FaceMut::set_surface`, `LaneMut::set_pcurve`, `EdgeMut::set_tol`, `EdgeMut::set_curve` (its contract widened, section 6), `EdgeMut::set_smooth`, `VertexMut::raise_tol` | `pm-topology` | sewing back |
| `Curve::Surface(SurfaceCurve)` | `pm-geometry` | the curve of a free Edge |
| `PCurve::affine_image` | `pm-geometry` | the PCurves of a box map |
| the measure of `DeepCheckError::EdgeOffTolerance` | `pm-analysis` (`check.rs`) | the gap of a held Edge, made callable for one Edge |
| the measures of Evaluate › Continuity | `pm-analysis` (`continuity.rs`) | acceptance of G1 to G3 |
| `compare_with_tolerance`, `classify`, `coincides` | `pm-numerics` | every decision on a measured quantity |

### Functions new

| Function | Crate | What |
|---|---|---|
| `SidePiece`, the Coons map of four sides | `pm-geometry` | moved from `pm-subd` (the type) and `from_faces::grid_of` (the formula, which is written out there for sampled sides); the map takes its four sides as functions of the share along them, which From Faces gives by arc length and Freeform by the parameters of the Lanes; From Faces calls it |
| `SquareMap` (`Sides`, `Box`, later `Tube`) with `point(s, t)` and `carried(&PCurve)`, which is `PCurve::affine_image` or its fit for a box map | `pm-geometry` | section 3 |
| `NurbsSurface::refined(u_knots, v_knots)` | `pm-geometry` | knot insertion and degree elevation per direction, the tensor product of `Nurbs::refined` |
| `KnotVector::greville(i)` | `pm-geometry` | Greville places (frames, symmetry) |
| `KnotVector::vanishing_order(i, x)` and the bound control points of a net for a PCurve, its range and an order | `pm-geometry` | section 5: a computation with knot vectors and a PCurve |
| `SurfaceDerivatives::matched_cross_derivative(order, own, across, side)` | `pm-geometry` | the target of order 1 to 3 (section 2); replaces the copy in the meowNURBS port |
| the constrained net solver, generalized from meowNURBS (a distance term beside the energy) | `pm-geometric-algorithms` | B (section 1, open point 1) |
| `FreeformFit` (prepared fit: B, the bound control points, frames, carried PCurves) and `EditField` (an entry's field, its refinement into a space, its symmetry σ) | `pm-geometric-algorithms` | sections 4 and 5 |
| `face_sides` public, `FaceAlgorithmsFaceRef::sides` | `pm-face-algorithms` | moved from `pm-features` |
| crossings of one Face with the Faces of its Body including neighbours, away from what they share | `pm-face-algorithms`, extending `crossing_faces` | section 7 |
| `VertexMut::set_point` (with the caller's duty to give the Edges and Lanes at the Vertex curves that end there) | `pm-topology` | the Vertices of free Edges (section 6) |
| `OperationsWorld::freeform(spec) -> Result<FreeformReport, OperationError>` | `pm-operations` | steps 1 to 10 |
| `FreeformError` (as `OperationError::Freeform`) | `pm-operations` | the codes of section [Contracts](#contracts) |
| `Feature::Freeform`, `OperationKind::Freeform`, `Token::Freeform` | `pm-features`, `pm-naming` | the feature |
| `FeatureSpec::Freeform`, `FreeformView` in `ReplyBody::Previewed` | `pm-protocol` | the definition and the view |

### Tolerances by kind

| Quantity | Kind | Tolerance |
|---|---|---|
| gap of a held Edge against `MAX_LOCAL_TOL` | length | `compare_with_tolerance(gap, MAX_LOCAL_TOL, LINEAR_RESOLUTION)`: `Less` holds where the Edges there bear it (next row); `Within` and `Greater` take the Face off (section 6a; the bound is the precondition of `set_tol`, a value at it is not stored safely) |
| gap of a held Edge against a tenth of the length of a shorter Edge there | length | `compare_exact(gap, largest_tolerance_borne)`: `Greater` takes the Face off. Exact, since it is the rule of the full check itself, which compares the length of an Edge with its minimum size exactly |
| deviation against the user's tolerance | length | `LINEAR_RESOLUTION`; `Within` meets it |
| normals of two rebuilt Faces folding back | direction | angle times the lever of the two Faces' box against the Edge's tolerance; `Within` fails |
| default direction: change of u along the pairs of sides | parameter | the parameter resolution of the Surface; `Within` as section 3 says |
| symmetry σ: nearest node | length | `LINEAR_RESOLUTION`; `Within` fails with `NotSymmetric` |
| whether the PCurve of a held Edge passes a span or runs along a knot line | parameter | `compare_parameters`; `Within` binds (section 5) |
| the Jacobian determinant of a sides map at a sample | determinant | `classify(det, PARAMETER_RESOLUTION · A)`, A the area of the box of the Face in the parameter plane; `Within` and the sign against the corners give the box map |
| G1 to G3, accepted | angle, relative difference of the curvatures, of their rates | `JOINT_LIMITS` (section 7) |
| G1 to G3, smooth | angle, curvature, rate over the lever | the tolerance of continuity of the kernel (decision 2) |

## Contracts

**`OperationsWorld::freeform`.**

- Preconditions (violated = bug): the Faces are distinct Faces of Bodies of the World; the parameters are in their ranges (the feature checked them); edits only with one Face; every node of an entry inside its space.
- Postconditions: every rebuilt Face has a regular, non-rational `NurbsSurface` of the degree asked and of the spans asked or chosen, over its square map; the IDs and names of every object are unchanged, but for the pieces, cuts and divided Edges of a Face that is split and along a Face that came off its Body (section 6a); held Edges keep their curves, with tolerances that every Edge bears (section 7, "Position"), and meet their order within the limits of a joint (section 7) outside the reliefs; the gap of a held Edge is that of the base net B, whatever the edits; free Edges lie on the new Surface exactly; the Body passes the full check; the rebuilt Face crosses no other Face of the Body; the result does not depend on the order of the Faces or on the memo.
- Errors (`FreeformError`, each a code with data, no text):

| Variant | Data | When |
|---|---|---|
| `NoChart` | face, reason `Pole`, `Wraps`, `OutsideSurface`, `Tube`, `BoxMap` | no square map (section 3); `BoxMap` while the box map is not built (section [State of the implementation](#state-of-the-implementation)) |
| `DirectionNotOnFace` | edge | section 3 |
| `DirectionAmbiguous` | face | section 3 |
| `FreeOnSharedEdge` | edge | section 2 |
| `NoCommonTangentPlane` | edge | section 2 |
| `NoTarget` | edge | the Face beside a held Edge has no normal or no curvature at a place of it (a pole on the Edge) |
| `EdgeOff` | edge, gap, most | section 6a, at a seam |
| `ContinuityMissed` | edge, order, measured | section 7 |
| `CornerOffTangent` | edge, angle | section 7 |
| `EditsOnPieces` | face | entries on a Face that is split ([section](#held-sides-whose-curvature-jumps)) |
| `ToleranceNotReached` | face, deviation (of the nearest net) | section 7 |
| `NetNotOrdered` | face, deviation (of the nearest ordered net; optional) | section 7 |
| `SidesNotOrdered` | face | ordered nets lie within the tolerance, but have too few spans to follow the held Edges, all of them seams (section 6a) |
| `Folds` | face, entry (optional) | section 7 |
| `EdgeFolds` | face, edge, order | section 7: the base net folds, or no net sought is ordered (`NetNotOrdered`, `SidesNotOrdered`), while one is with every Edge held to G1 at most, and none is with the G2 or G3 of this Edge added; where each order alone leaves a net, with that of this Edge added to those of the Edges before it |
| `EndsDiffer` | face, edge, order | a held Edge at an end of this Edge rules out its G2 or G3 for every net ([Corners that rule out G2](#corners-that-rule-out-g2)), and the rebuild fails because of it: the base net folds as for `EdgeFolds`, the spans sought end without an ordered net or without one within the tolerance (`ToleranceNotReached`), or with the order missed (`ContinuityMissed`), or the rebuilt Face crosses another one, which it does not with this Edge at G1 (`Crosses`) |
| `Crosses` | face, other | section 7 |
| `NotSymmetric` | entry | section 4 |
| `NotConverged` | face | a least squares without a unique solution, the length of a side or the measure of continuity does not converge |

- Parameter errors (`ParameterError`, checked by the feature before the operation): `DegreeOutOfRange { value }`, `SpansOutOfRange { value }`, `LengthNotPositive` and `NetToleranceTooFine { value }` for a tolerance that is not positive or below `LINEAR_RESOLUTION`, `ExtendOutOfRange { value }`, `RadiusOutOfRange { entry, value }`, `EditsNeedOneFace { count }`, `EntryWithoutPoints { entry }`, `EntryPointOutside { entry, point }`.
- Warnings (`FeatureWarning`): `ConditionUnused { edge }`, `EditsReplaced { entry }`, `EditsBound { entry }` (every control point of the entry is bound), `NetBound { face }` (every control point of the net is bound).

**Invariants of the types.**

| Type | Invariant | Established by |
|---|---|---|
| `SquareMap` | regular at every sample of the fit (the Jacobian determinant of one sign there, section 3); the sides of a `Sides` map are the four sides of the Face at the same parameter as their Lanes | its constructors, which fail with the reason of `NoChart` |
| the space of an entry | degree 1 to `MAX_NURBS_DEGREE`, spans ≥ 1, extension ≥ 0 | the feature's parameter check |
| `EditField` | its nodes inside its space | the parameter check |
| `FreeformFit` | valid for the input version and the parameters (without edits) it was made for; B meets the conditions as the acceptance measures them; the bound control points are those of section 5 | the operation, step 5 and 6; the memo key |
| memo of the feature | never changes a result: a hit returns what a miss computes | `pm-cache` rules; tested |

## Costs

A realistic World (the module `arena` of `pm-arena`): a part of a few thousand Faces, a Freeform on one to ten of them, nets of 6 × 6 to 30 × 30 nodes, at most 61 × 61. The cost is proportional to the rebuilt Faces and their nets, not to the World, except for the crossing check.

| Step | Cost | Note |
|---|---|---|
| places (4) | m_u · m_v evaluations of the input Surface, m = spans · 4 (p + 1) per direction: 24 × 24 for the default net (degree 5, one span), 144 × 144 for 6 spans, 720 × 720 for 30 spans at degree 5 | the dominant cost for a procedural Surface (a blend, a loft): about a microsecond per evaluation, so a millisecond for the default net and half a second for 30 spans; measured in the part tests |
| B on a sides map (5) | the Gram matrices O(m · (p + 1)²) per direction, the right-hand side O(m_u · m_v · (p + 1)); the general solve O(N · b²) for N free control points and the half bandwidth b = p_u · n_v + p_v, one factorization per pass; the separable solve O(n · (p + 1)²) per factorization | measured in the part tests |
| B on a box map (5) | the constrained system: O(N · b²) with N nodes and b the band (about (p + 1) · n_v); 59 × 59 at degree 9 is N ≈ 3,500, b ≈ 600: about 10⁹ operations, a second | the reason for `FREEFORM_MAX_SPANS`; measured, and the bound revised with the measurement |
| tolerance mode (5) | per count of a direction 13 lines of 4 (p + 1) places per span and their fit; then per net tried one fit, its deviation and its order; for an Edge that is off about 3 log₂ `FREEFORM_MAX_SPANS` nets with their acceptance | measured with the preview of the page, on a machine busy with other work: 0.2 s for a fill of 31 × 24 control points (6 × 4 spans found), 0.4 s for 27 × 53 (6 × 21), 0.7 s for 149 × 10 (6 × 4), 0.2 s for a guided loft with four held sides (12 × 1) |
| bound control points (6) | per held Edge its crossings with the knot lines, and one pass over the control points of the spans it passes: O(spans passed · (p_u + 1) · (p_v + 1)) | once per prepared fit; no factorization |
| one drag step (7, 8) | the entry's field O(nodes within the radius), Π_V O(N) (the bound control points stay), `new_from` over the moved spans, gaps unchanged (no bound control point moves, so S is B along every held Edge; free Edges are exact) | a few milliseconds for 30 × 30 |
| crossings (10) | boxes of the Faces of the Body against the box of the rebuilt Face, then intersections only where boxes overlap, restricted to the moved spans during a drag | its cost is not known: it runs in every preview, restricted to the spans that moved, and is the step to measure first in the part tests of section [Tests](#tests); only if it is too slow is it decided what a preview may leave out |

**Memory.** Per prepared fit: the places (m_u · m_v points, 24 bytes each: 14 kB for the default net, 12 MB for 720 × 720), B and S (N points each), the frames (3 · N directions), the bound control points (N flags), the carried PCurves. One prepared fit per Freeform feature; the memo holds one entry and drops it when its key changes.

**Dragging.** The drag is a preview of the feature with a changed `edits` (the UI sends `Preview` with the edited definition). The session regenerates the edited feature only (`RegenerationScope::EditedFeature`), from an input World of the same version, so the memo hits and steps 1 to 6 are skipped; what runs is steps 7, 8, 9, 10 and the mesh of the rebuilt Face. The memo is held in the feature by an `Arc` (`pm-cache` `Memo`), not part of its definition, equality or file form, so the copies of the feature that preview and edit make share it. Allocations per drag step: the control points of S and the new Surface; nothing in the inner loops. When the drag ends the UI sends the edit, and the part regenerates downstream as for every edit.

## UI

**Commands.** "Rebuild Face" and "Freeform" in the tab "Surfaces", both creating the feature Freeform (one module in `app/packages/ui/src/features/freeform-feature.tsx` with their commands). They differ in what they start with: Freeform with the first selected Face (edits need one) and without `split`, as a Face that is cut takes no edits; Rebuild Face with every selected Face and with `split`, so that the Faces stay in their Body where cuts allow it. Both open the same page; its section of edits shows a hint instead of the entries while more than one Face is chosen or the Face is cut. The tree names the feature by its token, "Freeform", whether it has entries or not: a name that followed the data would differ between the tree and the messages that name the feature.

**Back to the net.** A rebuilt Face keeps its name, so by its name it still belongs to the feature that made it, e.g. a loft; the net belongs to the Freeform. The way from the Face therefore asks which feature in effect rebuilt it last (`lastReshaping`: the Face, or the one it was cut from later, is among the Faces of the feature). Three ways open the page with the net again: a double click on the Face, "Edit Net" in its context menu, and "Edit Net" beside "Rebuild Face", enabled while one rebuilt Face or the feature itself is selected. "Edit feature" in the context menu opens the feature that made the Face. For every other Face of the model a double click opens the feature that made it, as a double click on the row of the feature in the tree does. "Rebuild Face" on a rebuilt Face makes a second Freeform on top of the first.

**Property page.**

| Section | Fields |
|---|---|
| Faces | selection of Faces (several; one when entries exist) |
| Net | degree u, degree v (1 to 11); spans by a tolerance (the default, 0.01 mm) or by numbers u, v (1 to 50; switching from the tolerance takes the counts found); direction (an Edge, empty = automatic); below it per Face the spans and control points of its net and how far it lies from the Face, as the kernel reports them. Extend and shrink wait for the box map (State of the implementation). "Split where the sides change" is the option `split`; while it is on, a line per Face that was cut says into how many pieces, and one per cut where it runs and whether the nets meet smoothly there ([section](#held-sides-whose-curvature-jumps)). |
| Edges | the Edges of the chosen Faces with a tag each: Free (open Edges only), G0, G1, G2, G3; the default shown as the kernel reports it; picking an Edge in the view cycles its tag, as meowNURBS does with its pieces (the same continuity options). The rows and the tags are there also where the feature fails (below) |
| Edits (Freeform only) | the entries: picked nodes, frame (world, surface, rows, plane with a plane reference), offset dx, dy, dz, falloff radius, symmetric (a plane reference), enabled, delete |
| Display | the deviation of the rebuild as a colour map on the Face; a key that shows the original Face while it is held (not built) |

**In the view.** The net of the Face (nodes and the lines between them) from the view the kernel sends; bound nodes grey (they do not move); nodes picked by a click, the modifier of the selection (Shift, Ctrl or Cmd) adds or removes, Alt picks a row, Alt with the modifier a column (the picking is screen computation on the positions the kernel sends; picking by a box is not built). The manipulator of the control points (`modes/manipulator.ts`, its drag of an offset in `modes/offset-drag.ts`, shared with `modes/control-points.ts`) stands at the middle of the picked nodes with the axes of the frame of the entry a drag changes: the world, the frame of the Surface at the first picked node, or the axes of its plane (the kernel sends the frame per node and the axes of each plane entry). A drag along an arrow sets the offset of the entry along that axis: the first drag on a selection creates an entry in the space of the current net; further drags on the same selection and frame change that entry. The preview is the full preview of the feature (`fullPreview`), the result itself.

**View from the kernel.** `ReplyBody::Previewed` gets an optional field `freeform: Option<FreeformView>`, as the loft has `connectors`: per rebuilt Face the net (degree, spans, the nodes of S and of B), the bound nodes, the frames per node (world, surface, plane of each entry in use), the Edges with their default and their used condition and the continuity measured, the deviation of B (maximum, mean, where; per vertex of the Face's mesh for the colour map), the `direction` used, and per entry the nodes of the current net it moves and the share kept. The UI computes nothing of it.

**What the page shows where the feature fails.** A failed Freeform has no nets, so `freeform` is empty then; the Edges of the chosen Faces with their conditions do not depend on a net and come in a field of their own, `freeform_edges: Vec<FreeformEdgeChoiceView>` (the Edge, its default condition, the condition asked, the side of the net), read from the state before the feature (`OperationsWorld::freeform_edges`). The page draws the rows of the Edges, their joints and their tags always from this field, never from the nets, so a user takes back what the feature fails at where they asked for it, also in a Freeform that fails as soon as it is opened. The button that turns the net takes the sides from it while there is no net.

| Answer to the preview | Rows and tags of the Edges | What an Edge misses, the share an entry keeps, the deviation, the net |
|---|---|---|
| nets | from `freeform_edges` | from the nets |
| the feature fails | from `freeform_edges` | not shown: they belong to a net that is not there |
| the preview is refused as a whole | those of the last answer, while the Faces are the same | not shown |
| none yet, or a Face that does not resolve | none for that Face | not shown |

**i18n keys** (English and German, as every key):

| Key | Text (English) |
|---|---|
| `token.Freeform` | Freeform |
| `freeform.rebuildFace` | Rebuild Face |
| `tip.freeform` | Move control points of a face rebuilt as a NURBS surface; its edges keep their continuity to the faces beside them. |
| `tip.rebuildFace` | Rebuild faces as NURBS surfaces with an even net of control points, within a tolerance or with a chosen number of spans; their edges keep their continuity. |
| `command.editNet` | Edit Net |
| `tip.editNet` | Open the net of a face rebuilt by Freeform or Rebuild Face again and move its control points. A double click on the face does the same. |
| `freeform.section`, `freeform.faces`, `freeform.facesHint` | Freeform / Faces / Pick faces of solids or surface bodies. Each is rebuilt on its own. |
| `freeform.net`, `freeform.degreeU`, `freeform.degreeV`, `freeform.spansU`, `freeform.spansV` | Net / Degree U / Degree V / Spans U / Spans V |
| `freeform.spansBy`, `freeform.spansTolerance`, `freeform.spansFixed`, `freeform.tolerance`, `freeform.spansKept`, `freeform.netFound`, `freeform.netOf` | Spans by / Tolerance / Number / Tolerance / A face shaped by hand keeps the spans its net had when it was first shaped. / {n0} × {n1} spans, {n2} × {n3} control points, at most {n4} mm from the face. / {o0}: {text} |
| `freeform.split`, `freeform.splitInto`, `freeform.cutSmooth`, `freeform.cutTangent`, `freeform.cutSharp`, `freeform.editsSplit` | the option, the line of a Face that is cut, the line of a cut by how the nets meet there, and the hint in the section of edits of such a Face |
| `freeform.direction`, `freeform.directionHint` | Direction / Pick an edge of the face along which U runs; empty for the side along which the face changes most. |
| `freeform.edges`, `freeform.edgesHint`, `freeform.free` | Edges / Click the tag of an edge to change its continuity. Free is offered on open edges only. / Free (the labels of G0 to G3 are those of meowNURBS, and so are the tags of the Edges in the view) |
| `freeform.edits`, `freeform.editsHint`, `freeform.editsOneFace`, `freeform.entry`, `freeform.frame`, `freeform.frameWorld`, `freeform.frameSurface`, `freeform.framePlane`, `freeform.plane`, `freeform.offsetX`, `freeform.offsetY`, `freeform.offsetZ`, `freeform.radius`, `freeform.symmetric`, `freeform.enabled`, `freeform.deleteEntry`, `freeform.kept` | Edits / Pick control points of the net (Shift adds, Alt a row, Alt + Shift a column) and drag the arrows. / Edits move the control points of one face: pick a single face to edit its net. / Entry {n0}: {n1} control points / Frame / World / Surface / Plane / Plane / dx / dy / dz / Falloff / Symmetric to / Enabled / Delete the entry / {n0} % kept |
| `freeform.extend`, `freeform.shrink`, `freeform.showOriginal` | (not built) Extend / Shrink to the face / Hold {key} to show the original face |
| `error.Operation.Freeform.<Variant>` | one per variant of `FreeformError`, with `{o0}` for the Edge, Face or entry and `{n0}` for numbers |
| `error.Parameter.<Variant>` | one per new variant of `ParameterError` |
| `warning.Freeform.ConditionUnused`, `warning.Freeform.EditsReplaced`, `warning.Freeform.EditsBound`, `warning.Freeform.NetBound` | The condition on {o0} is not used: no chosen face has this edge. / Entry {n0} was made on another net and is applied approximately. / Entry {n0} moves nothing: the held edges bind all its control points. Use more spans. / The held edges bind every control point of the net of {o0}: none is left to move. Use more spans, or hold the edges with a lower continuity. |

## Translation of old files

The old feature `freeform` (created by the old commands `rebuildFace` and `freeform` alike; the old UI labelled it by whether it had edits) becomes `FeatureSpec::Freeform`. The translator has a module for it, `kernel/crates/fwpart/src/freeform.rs`, called for `type: "freeform"`.

| Old field | New | Rule |
|---|---|---|
| `faces` | `faces` | the Face references located by the `located.faces` block (points with normals), as for every old Face reference |
| `degreeU`, `degreeV` | `degree` | as they are (old range 2 to 9 lies in 1 to 11); missing: 5 |
| `spansU`, `spansV`, `useTolerance`, `tolerance` | `spans` | `useTolerance` true: `Tolerance { tolerance }` (missing: 0.01 mm); else `Fixed { spansU, spansV }` (missing: 1). The translator does not read `useTolerance` yet: true is unsupported. |
| `direction` | `direction` | null: none; an Edge reference: located as the translator locates old Edge references (by their point). With entries the `direction` the old net gives (below) |
| `extend` | `extend` | percent / 100; negative values were read as 0. Until the box map is built the feature has no `extend`, and a value above 0 is unsupported |
| `shrink` | `shrink` | as it is; missing: true. Until the box map is built the feature has no `shrink`, and false is unsupported |
| `edges` | `edges` | every Edge of every Face gets an explicit condition: the old entry where there is one (`Free`, `G0` to `G3`); otherwise the old default, which the translator evaluates on the translated input: `Free` on an open Edge, G1 where the normals of the two Faces lie within one degree of each other at nine places at equal steps along the Edge, its ends among them (the old rule; `OLD_TANGENT_ANGLE` and `OLD_TANGENT_SEGMENTS` of the translator, judged by Evaluate › Continuity), G0 otherwise. So the result does not depend on the difference between the old and the new default. |
| `edits` | `edits` | per entry, below |

**An entry.**

| Old | New |
|---|---|
| `of` [nu, nv] | the space: degree = the feature's degree, spans = of − degree per direction, extension = the feature's `extend`; where of − degree < 1, degree = of − 1 and spans = 1. This is exactly the space whose Greville places the old implementation matched old nodes to when the net size had changed (`resolve_points` in the old `edits.rs`). |
| `points` [[i, j]] | the nodes, transformed by the symmetry τ of the square that takes the old net's orientation to the new one (below) |
| `frame` `world`, `surface`, `plane` + `plane` | the same frame; the plane reference translated as for sketches (`{"kind": "std"}` the base planes) |
| `dx`, `dy`, `dz` | the offset, re-expressed in the axes of the new frame, which are those of the old one up to their order and signs (below); a number as it is; an expression (`"=back"`) as every driven number of an old file is translated ([variables.md](variables.md)): its value from the variable table of the file, and the expression as the driver of the offset (`FeatureParameter::MoveOffset`), composed as `-(…)` where its axis is reversed, nothing from the located block |
| `proportional` | `radius`, an expression as the driver `FeatureParameter::MoveRadius` |
| `symmetric` | `symmetric`, the plane reference translated |
| `disabled` | `enabled` = not `disabled` |

**Orientation of the net.** The old net was laid by an affine box in the old parameter plane, turned to the smallest area or along the old `direction`; the new net by the square map of section 3. On a four-sided Face whose old box was its own rectangle (an iso-parametric Face, the case of every Face of the corpus checked so far), the two nets have the same nodes up to a symmetry τ of the square. The corners of the old net (from the located block) must each coincide, within the reach of the references, with a corner of the Face, so that the side from the old (0, 0) to (n, 0) is a side of the Face. The translator writes its first Edge as the `direction`; the new net then runs along the old net, or against it along u where that side runs against the Loop of the Face (the new net always has S_s × S_t along the normal of the Face; the old one could have either sense). So τ is the identity or the reversal of u, whatever the old net was (a turn by a quarter, an exchange of u and v and a reversal of v all become the reversal of u or nothing once the first side is chosen), and the nodes of every entry are transformed by it: (i, j) to (n − i, j) under the reversal. On every other Face the nets differ: the design places each node of an entry at its old position in space and takes the nearest node of the new square, logged as approximate; that is not built (no such Face can be rebuilt before the box map), and the translator refuses such a net as unsupported. An entry on a feature of several Faces is unsupported as well: the kernel refuses it (an entry names control points of one net).

**Axes of the frames.** The offset of an entry is re-expressed in the axes of the new frame:

| Frame | Old axes | New axes | Offset |
|---|---|---|---|
| `world` | x, y, z | x, y, z | as it is |
| `surface` | the unit u derivative, the unit v derivative, the outward normal | the unit s derivative, n × it, the outward normal | dx negated where τ reverses u, dy and dz as they are |
| `plane`, old `front` | X, Y, Z | Top: X, Y, Z | as it is |
| `plane`, old `top` | X, −Z, Y | Front: X, Z, −Y | (dx, −dy, −dz) |
| `plane`, old `right` | −Z, Y, X | Right: Y, Z, X | (dy, −dx, dz) |
| `plane`, a plane feature or a planar Face | the old axes of the plane | its axes in the kernel | unsupported: the located block gives no old axes of such a plane |

The rows of the standard planes follow from the old frames of the sketches (the translator's `standard_frame`) and the frames of the base planes of the kernel: the translator computes the order and signs from both, it has no table of them. The old frame of the surface had the unit derivatives along u and v, which are not perpendicular where the net is not orthogonal; the new one is orthonormal (section 4). An old dx or dy in the frame of the surface therefore moves along a slightly other direction where the old net was skew; dz along the normal is the same in both. Every entry of the corpus in the frame of the surface moves along the normal only.

**What the result is.** The base nets of the two kernels are fits of the same Face under the same conditions and differ within their fit errors; an entry in the same space with the same nodes and offsets moves the same nodes by the same amounts. Where the old implementation differs: it rebuilt the Faces of the list one after another, each meeting the ones before; the new feature is independent of the order (section 2), and the results differ within the fit error at Edges between two rebuilt Faces. The old implementation allowed held Edges to be off by up to three times its fit tolerance plus 0.01 mm; the new one allows `MAX_LOCAL_TOL` (open point 3). The old implementation refused periodic Faces and G2 or more on Edges inside the net; the new one takes them by its rule (a tube in a later stage), which no old file contains. The old implementation held the Edges inside the net softly: an entry moved them by about 10⁻⁴ of its offset, and the tolerance of the Edge took the gap. Here they are held exactly (section 5), so an entry on control points of a span such an Edge passes moves less than in the old file. Every Face of the corpus checked so far has its Edges on the sides of its net, where both hold the same rows.

**What the translator needs in the located block** (a new block `freeform`, per Face name):

| Key | What |
|---|---|
| `corners` | the four corner nodes of the old net in space, in the order (0, 0), (n, 0), (0, m), (n, m), as `located.freeform.<face name>.corners`; required where the feature has entries, a file with entries without them is not located |
| `nodes` | for every entry and every picked node its position in space on the old base net (only needed for Faces with a box map; not read until the box map is built) |

The locator that writes `located` blocks for old parts was not found in this repository nor in the old one; the block `freeform` has to be added to it.

**The old corpus.** Fifteen old parts contain the feature, 16 features in all, 8 of them with entries (in `tests/fixtures`, `tests/real-parts`, `tests/probe-parts`, `tests/user-check` and `hard-bugs` of the old code base). All use `extend` 0, `shrink` true, no `direction`, no `edges`. Degree 5 with one span in most; `classa-freeform` and `p06-mouse-freeform` degree 5 with 2 × 3 spans and an entry in the frame `surface` with an expression for `dz`, a falloff of 1 to 2 and symmetry about the old standard plane `right`; `fillet-keeps-to-a-chamfer-edge-180809` and `chamfer-slot-rim-mitres-160114` an entry in the frame `world` on a 6 × 6 net; `fillet-top-rim-of-a-fill-215541`, `thicken-closed-sheet-corners-215823` and two parts of `hard-bugs` degree 2 with an entry on a 3 × 3 net; `classa-rebuild-face` eight Faces without entries. In every entry `of` equals the net of the feature, so no entry is re-expressed.

## Tests

**Unit tests** (every public function, normal case and the special cases its description names; the special case against the general one):

| Function | Tests |
|---|---|
| Coons map of four sides (moved) | From Faces' existing tests pass unchanged; four lines of a rectangle give the affine map |
| `SquareMap::Sides` | an iso-parametric Face gives an affine map (special against general); the PCurves of the sides are grid lines at the same parameter; continuation beyond the sides along end tangents; four sides that bend into each other: a sample with a determinant that is not positive, and the box map |
| `SquareMap::Box` | the tight box of a Face, the domain with `shrink` off; the PCurves carried by `PCurve::affine_image` (a circle into an ellipse) and fitted where it has no image at the parameter of the Edge (a sinusoid under a turned box); `Pole`, `Wraps`, `OutsideSurface` |
| `NurbsSurface::refined` | the same Surface at samples within rounding; no new knots: identity; degree elevation and knot insertion together |
| `KnotVector::greville` | uniform clamped knots; against the mean of the knots |
| `SurfaceDerivatives::matched_cross_derivative` | G1 keeps the length and lies in the tangent plane; G2 sets the normal part only; G3; an own derivative already matched is returned unchanged; a flat other side |
| the constrained solver with a distance term | a plane fitted exactly; a quarter cylinder within the fit accuracy with G1 sides measured; the separable solve on a sides map equals the general solve (special against general) |
| the bound control points | a held side of order k: rows 0 to k; an inner knot line; an Edge through spans: every control point of the spans it passes; a PCurve within the parameter resolution of a knot line. The rule against its meaning: for every free control point the basis function and its derivatives across up to k vanish at dense samples of the Edge, and for every bound one some do not, except the ones bound by a `Within`. D in V unchanged; S equals B along every held Edge after an edit |
| `EditField` | identity in its own space; exact refinement into a nesting space; least squares otherwise; falloff weights; σ for each of the eight symmetries; `NotSymmetric` |
| `face_sides` (moved) | its existing tests |
| crossings with neighbours | two Faces sharing an Edge that cross away from it; two that only touch along the Edge do not cross |
| `EdgeMut::set_curve` with another curve at the same parameter, `VertexMut::set_point` | the full check passes after a consistent replacement |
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
| a plate with a hole, the plate Face rebuilt with an edit near the hole, on a net of many spans and on one of one span | box map; the control points of the spans the rim of the hole passes stay, the Edges keep the gap of B, the share kept below one; with one span everything is bound (`EditsBound`) |
| a lofted Face in tolerance mode | the spans chosen; the deviation within the tolerance |
| a fill whose Surface one span meets with a net that swings, in tolerance mode | the spans that order the net |
| a trimmed spline Face with `shrink` off and with `extend` | the net over the domain; beyond the Face |
| a symmetric Face with a symmetric entry, then the block widened | still symmetric after regeneration |
| an entry in a plane frame, a disabled entry | the frames; disabled ignored |
| an edit that folds the Face; an edit that pushes the Face through the opposite Face | `Folds` with the entry; `Crosses` |
| an upstream change of the Face (a longer extrusion) with edits | the net size kept; edits at the same places |
| the fifteen old parts of the corpus | translated and regenerated; counts, volumes and areas against the old results within the fit tolerance |

## Open points

None. Decided at the sign-off:

1. **Edges through spans are held by the mechanism of meowNURBS,** one solver for both features: positions by multipliers until their residual is within the tolerance, the orders of derivatives as rows whose weight follows from the width of a span. Strict priority (each order within the null space of the orders before) needs no weights, but its rank is a threshold on rows that become nearly dependent wherever an Edge clips the corner of a span, and the result jumps with it. Freeform's sides map is built first: it does not depend on this, and it covers every Face of the old corpus checked so far. On a side of the net nothing was open: its rows are fitted to the Edge and its targets and then stay.
2. **The kernel owns the tolerance of continuity,** by one rule for all orders: the mismatch of order k times lever^k / k! (the gap it makes over the lever, the diagonal of the Face's box) against the tolerance of the tangency rule of the kernel; for G1 that is the rule of `joins_smoothly_along`. It decides which Edges are smooth. meowNURBS, which takes `ContinuityTolerances` from the UI today, moves to it with its own design. **Changed after the sign-off:** the acceptance of a Freeform has limits of its own (section 7). As the measure of what is accepted, the kernel's rule asked for up to three times the control points, or refused the Face, over angles a sixteenth of what the check of continuity calls tangent.
3. **The cap of an Edge's tolerance stays** (`MAX_LOCAL_TOL`, 1 µm; the old implementation allowed 0.01 mm and more). In the mode `Tolerance` the spans grow until the Edges hold; where they do not, and in the mode `Fixed`, the Face comes off its Body with a warning (section 6a; until 2026-12-27 the feature failed). A net of degree 5 with one span along a long arc may miss 1 µm, and 14 of the 16 old features have one span: the 15 old parts are measured with the sides map, and only if one misses does its translation raise its spans. A World with a wider bound of its tolerances is rejected: it softens every operation after it.
4. **Tube Faces are a second stage.** A periodic net around a tube follows from the rule (the rings are the held sides); until it is built such a Face gives `NoChart { reason: Tube }`, as the earlier implementation refused periodic Faces. No old file contains one.
5. **A shared sharp Edge gets the condition "follows", as a stage after the local face operations are built,** on their skin and not on a mechanism of its own: the Edge becomes the intersection of the new Surface with the Surface of the Face beside it, which grows or is cut back to it (the row "sharp" of the rule for Edges in [local-face-operations.md](local-face-operations.md), with the rebuilt Surface as the image of the Face). Until then `FreeOnSharedEdge`. A held Edge through spans binds every control point of the spans it passes (section 1), so a trimmed Face between held Edges can be edited only away from them. A tangent Edge cannot follow (the two Surfaces do not cross there) and stays held.

## State of the implementation

Built in the first stage, on the sides map:

| Layer | What |
|---|---|
| `pm-numerics` | `agrees_to_order_within` (the rule of open point 2), `Cholesky::solve_points` |
| `pm-geometry` | the Coons map of four sides (`SidePiece`, `coons_point`, `coons_derivatives`, moved from `pm-subd`), `SidesMap` (the square map on four sides, with `carried` for the PCurves), `NurbsSurface::refined`, `refined_points`, `refined_net`, `net_value`, `KnotVector::contains_space`, `clamped_uniform`, `support`, `nonvanishing_order` (named `vanishing_order` above; the Greville places are the existing `greville_abscissae`, no `KnotVector::greville`), `SurfaceDerivatives::normal_term` and `matched_cross_derivative` |
| `pm-topology` | `FaceMut::set_facing`, `VertexMut::set_point`, the contract of `EdgeMut::set_curve` widened |
| `pm-face-algorithms` | `face_sides` moved from `pm-features`, as `FaceAlgorithmsFaceRef::sides` and `side_lanes` |
| `pm-analysis` | `AnalysisEdgeRef::missed_continuity`: the kernel's rule of open point 2 on the samples of Evaluate › Continuity, the lever the box of the two Faces of the Edge as for `joins_smoothly_along` |
| `pm-operations` | `OperationsWorld::freeform` with `FreeformSpec`, `FreeformReport` and `FreeformError` (`NoChart` with the reason `BoxMap` for what the box map would take, and `NoTarget` and `NotConverged`, which the table of errors above lacked) |
| `pm-geometric-algorithms` | `freeform_base` (B on a sides map, pass by order, the least squares of the rest in a `SymmetricEnvelope`, its deviation), the spans by tolerance (`fewest_spans`, `NetSearch`, `passing_count`), `freeform_bound` (section 5), `freeform_places`, `freeform_edited` (the entries, their frames, symmetry and re-expression, Π_V, the kept share, `Folds` per entry), `freeform_frames` |
| `pm-naming` | the token `Freeform` |
| `pm-features` | `FreeformFeature` (faces, `NetSpace`, direction, `FreeformCondition` per Edge reference, `FreeformEntry` with `FreeformFrame` `World`, `Surface`, `Rows` (the directions of the two rows of the net), `Axes` (given as directions, e.g. those of a view) or `Plane(PlaneChoice)`; the strokes, among them `FreeformTransform` for a turn or a scaling), the report its regeneration puts into the state it makes, `State::freeform` (`FreeformFeatureReport`: the operation's report, the frames of B per control point, the index of each entry among those in use, the axes of each entry's frame where they are the same at every control point), from which the session reads the view of a preview without a second rebuild, as it reads the report of an Edit Curve from its curve, the warnings `ConditionUnused`, `EditsReplaced`, `EditsBound`, the errors of the parameters, `FeatureParameter::MoveRadius` beside the existing `MoveOffset` (the numbers of the entries, driven by expressions) |
| `pm-protocol` | `FeatureSpec::Freeform` with `FreeformEdgeSpec`, `FreeformEntrySpec`, `FreeformFrame`; `ReplyBody::Previewed { freeform: Option<FreeformView> }` with per Face the degree, the spans, the counts, the deviation, the nodes of S and B, the bound nodes, the frames, the Edges with their default and used conditions, the `direction` used, and per entry the nodes it moves, the share kept, whether it was refitted and the axes of a plane frame |
| `pm-api` | the mapping of the spec and the view, the error codes, and the session test |
| UI | `features/freeform-feature.tsx` (the module with the commands Freeform and Rebuild Face, the page, the tags of the Edges in the view, the numbers of the entries), `modes/freeform-nets.ts` (the nets, the picking, the manipulator on the picked nodes), `modes/offset-drag.ts` (the drag of an offset by the manipulator, shared with `modes/control-points.ts`), the icons `freeform` and `rebuildFace`, i18n in English and German |
| translator | `kernel/crates/fwpart/src/freeform.rs` by section [Translation of old files](#translation-of-old-files): the old default of every Edge written out, the `direction` and the reversal of u from the corners of the old net, the offsets re-expressed in the new axes, tested on small old parts written in the tests |

### Rectangular nets on trimmed sheets

The default orientation follows the parameter u of the original Surface. An explicit direction follows the chord of that Edge in the parameter plane, in Lane order. The other axis keeps the facing of the original Face. The rectangle encloses the boxes of every PCurve in that frame. Sampling the full rectangle keeps the same space of basis functions under holes and outside the trims.

| Boundary and fit | Result |
| --- | --- |
| A regular four-sided map | Keep the side fit and its continuity conditions. |
| No four sides or a folded sides map, with free non-winding trims | Fit an unbound rectangular net and carry each PCurve into the square using the inverse affine map. |
| Held trims on the perimeter of the box | Keep each held Edge and its condition. Fit the rows that touch its interval. |
| A held trim through the interior, overlapping intervals, or a free image that changes the Edge parameter | Refuse with `BoxMap`. |
| A winding boundary or a box outside the Surface | Refuse without extending the Surface. |

For a held trim the entire PCurve box must lie on a side within the tolerance of the Edge, measured with the parameter scales of the Surface. The Lane must advance along that side. Sort the intervals by their starting parameter, reject overlap beyond the combined tolerances and fill uncovered intervals with straight segments in the parameter plane. These intervals belong only to the fit. They introduce no new Edges. The sides map gives the held intervals their shares by length. The position and continuity checks on the rebuilt Faces still apply.

Use the derivative of the original Surface through the map as the transverse direction in the first derivative pass, including the free ends of a partially held side. Taking that direction from the position fit introduces a change of tangent at the end of the held interval. The higher orders continue to use the derivatives of the preceding net.

For H held intervals, ordering costs O(H log H) time and O(H) space. A free rectangular fit uses the unconstrained least-squares solve. Computing bounds and transforming the trims costs two affine images per Lane, linear in the number of control points of its PCurve. Both Loops of a trimmed annulus survive, with their original Edges, Vertices and names. The geometry on these free trims follows the fitted net and its edits.

Not built in this stage, each a point of its own:

- **Entries on a Face that is split** ([section](#held-sides-whose-curvature-jumps)): an entry has to name its piece.
- **The names of the nets of a Face that is split:** the page lists a line per net, all with the name of the Face. "Piece 1 of 3" from the i18n tells them apart, together with the entries per piece.
- **An Edge that is almost tangent and not named** (its Faces turn by more than the tangency rule of the kernel allows, but by at most 0.1°) is held in position only and may turn by some tenths of a degree afterwards: measured from 0.003° to 0.36° and from 0.007° to 0.18° on one Face that is split. No warning tells it. The condition G1 on such an Edge asks for the tangency; on that Face it leaves 0.0001° and 0.0098°, with 343 control points instead of 253. The way out by default is the rule that a joint gets no worse than it was: an Edge whose Faces turn by at most 0.1° everywhere along it is held tangent without being named, and the net is accepted place by place up to the larger of 0.01° and the angle at that place before; the page shows the angle where it is above 0.01°. A prototype of this rule reached the same 0.0001° and 0.0098° on that Face.
- **Faces beside a very short bent side:** two lofted Faces with a side of 0.35 mm and one of 1.3 mm that turn by about 13° miss that side by 0.0016 mm and 0.0019 mm at the largest number of spans, where 0.001 mm is allowed, and are refused with `EdgeOff`. The cause is not known.
- **Held trims on a box map**, images requiring a change of Edge parameter, `extend` and `shrink` off.
- **The tube map** (`NoChart { reason: Tube }`, open point 4).
- **Edges held through spans** (open point 1): on the sides map every held Edge lies on a side.
- **The reliefs at Vertices** where two held Edges ask incompatible derivatives (meowNURBS's Vertex rule): the acceptance reports or refuses `CornerOffTangent` and `ContinuityMissed` there instead (section 7), and an Edge that is missed takes its Face off (section 6a). At G2 beside a tight round this is what keeps the order from being reached, not the number of spans ([Corners that rule out G2](#corners-that-rule-out-g2)).
- **Crossings with the neighbours** away from what they share: the acceptance asks `crossing_faces_of`, which leaves out Faces that share an Edge or a Vertex with a rebuilt Face.
- **The meowNURBS port on the shared target** `matched_cross_derivative`: it keeps its own copy until its own design moves it.
- **The memo of the prepared fit** (F2, F3): every regeneration and every drag step fits B again.
- **In the UI:** the deviation as a colour map; the fields of `extend` and `shrink` (they wait for the box map).
- **In the translator:** an old net not laid on the corners of its Face (the placing by the old positions of the nodes, which needs the box map first), the frame of a plane feature or a planar Face (the located block gives no old axes of such a plane), entries on a feature of several Faces, and `useTolerance`, `extend` above 0 and `shrink` off: each is unsupported. The block `located.freeform` is written by no locator yet ([fwpart-compatibility.md](fwpart-compatibility.md), prerequisite 1), so the fifteen old parts of the corpus are not translated: those with entries need the corners, and none carries a block `located` at all.
- **The part tests** under `kernel/parts/freeform/`: the rows of the table of part tests are covered by the tests of the operation (`pm-operations`, `freeform_tests.rs`: the plane, the round with its corners, two Faces in either order, free Edges and Vertices that follow, the bound share, folds and crossings) and of the feature (`pm-features`, `freeform_tests.rs`: names, entries and their warnings, a disabled entry, conditions, references); the rows that need the box map, `extend` and `shrink`, a class-A part of eight Faces and the corpus do not run.

**Measured cost of a regeneration** (the optimized test build on the development machine, the top of a block of 20 × 10 × 5 mm, its Edges G0, best of five): a net of 6 × 6 control points (degree 5, one span) 1.0 ms without and 1.6 ms with an entry; 20 × 20 (degree 5, 15 spans) 21 ms with or without an entry. Every drag step regenerates the feature: on a net of 20 × 20 control points that is about 21 ms of each step until the memo of the prepared fit is built (the round trip, the tessellation and the drawing come on top, not measured here).

**Measured on the sides map.** The derivative of order m across a held side at a corner is fixed by the row of the side it meets, which a lower pass fitted (section 1: the corner control points are held from the lowest pass that reaches them). Where a G1 side meets a G0 side, G1 at that corner is therefore as accurate as the end tangent of the fitted G0 side, and a least squares to positions fits end tangents far worse than positions. A round of radius 4 between two planes, held G1 to the planes and G0 to its two arcs (the end caps), rebuilt at degree 5: the largest angle between the normals along the lines is 3.3·10⁻⁴ rad with one span along the arcs, 1.1·10⁻⁵ with three, 6.1·10⁻⁷ with six and 1.8·10⁻⁸ with twelve, and it lies at the corners; the gaps of the arcs are below 10⁻⁵ mm from three spans on. The kernel's rule over the lever of the two Faces (about 18 mm) asks 5·10⁻⁷ rad, so the round is smooth from twelve spans on and misses G1 below. Most Faces of the old corpus have one span (section [Translation of old files](#translation-of-old-files)) and will miss it the same way where a G0 Edge meets a G1 Edge at a corner. Whether the corners should take the higher-order targets of the side they meet already in the lower pass (the Vertex rule of meowNURBS, which this stage does not build) is a decision for the design, not made here.

### Corners that rule out G2

Two Surfaces that meet with G2 along an Edge have the same normal curvature in every direction at each of its points, its ends included. A held Edge that leaves an end of it keeps its Curve and lies on the rebuilt Face, so the curvature of that Curve towards the normal is the normal curvature of the rebuilt Face in its direction. Where the Face beside has another one in that direction, no Surface has G2 along the whole Edge, whatever its net. `ends_differ` in `freeform.rs` of `pm-operations` tests exactly this; a difference no larger than the limits of the acceptance (section 7) rules nothing out.

The case it was found on: a trough with an inner Face of radius 40 mm between two rounds of 1 mm, extruded by 200 mm, the inner Face rebuilt at degree 5 by 3, the arcs at the ends G0. The arcs bend by 1/40 towards the normal, the rounds by 1 away from it: the difference at the four corners is 1.025 1/mm for every net. Measured with G2 at both long Edges, degree along the arc and spans along it:

| Spans | 1 | 2 | 4 | 8 | 16 | 32 | 64 | 100 |
|---|---|---|---|---|---|---|---|---|
| Degree 5: largest deviation in mm | crosses | folds | crosses | 2.80 | 0.70 | 0.18 | 0.044 | 0.018 |
| Degree 7 | folds | folds | crosses | 1.04 | 0.26 | 0.066 | 0.016 | 0.0067 |
| Degree 9 | crosses | crosses | 1.65 | 0.51 | 0.13 | 0.032 | 0.0081 | 0.0033 |
| G2 missed at the corners in 1/mm (every net that is there) | | | 1.025 | 1.025 | 1.025 | 1.025 | 1.025 | 1.025 |

Within the Edge the net does turn to the round: with 8 spans along the trough its curvature is −1.09 at a tenth of the Edge and −1.02 in the middle, against −1. With G2 at one of the two Edges and one span the net folds, and with G1 there it does not, which is what the message says. A tension below 1 does not help: at 0.1 every net tried folds, G1 included.

What G2 needs here, in this order: the reliefs at Vertices, which free the ends of the Edge from the condition; then spans near the Edge as short as the round is tight. In a computation in the plane of the profile alone, quintic nets with G2 at both ends stay within 0.26 mm with 10 control points and 0.0038 mm with 16 where the inner knots crowd towards the Edges, against 0.56 mm with 21 on equal spans. Neither is built.

## Rejected

- **Conditions at samples of a held Edge through spans, and V as the null space of their rows.** A displacement that vanishes at the samples moves the Edge between them: with as many samples per span as the fit takes, a piece of degree 5 by 5 keeps most of its 36 directions, and an entry of 2 mm takes the Edge off the Surface by far more than `MAX_LOCAL_TOL`. With samples enough to pin a curve the null space is the space of the bound control points of section 5. In between, the rank of the rows is decided by a pivot threshold on a matrix whose singular values fall off without a gap.
- **The larger space for a held Edge whose PCurve is a line or a conic in the square.** A displacement divisible by the equation of such a curve vanishes on it exactly: for a line it leaves p_u · p_v of the (p_u + 1) · (p_v + 1) directions of a span. It is not used: the space would depend on the kind of the PCurve (a line fitted as a NURBS curve binds everything), and a held Edge a hair off a line would lose all of it.
- **Soft conditions on the Edges inside the net** (the earlier implementation: a weight, the Edge moved by about 10⁻⁴ of the offset of an entry, its tolerance grown to the gap). The kernel caps the tolerance of an Edge at `MAX_LOCAL_TOL`, and the weight is a number fitted to parts.
- **A geometric instead of the parametric space V.** Moves of the row next to a G1 side within the tangent plane of the other side would keep G1 and give the user more freedom near held Edges. V as it is, is linear, the same for the three coordinates, and keeps every order at once (section 1).
- **The automatic turn of the box** to the smallest area, as the earlier implementation turned the box of a Face without four sides. That decision flips with small changes of the Face and moves every edit. The box follows the `direction` Edge or the u axis; old Faces with a turned box are translated by place (approximate, logged).

## Links

Added with the first stage: [class-a-surfacing.md](class-a-surfacing.md) (layers, strokes, joints between sheets, the tree), [README.md](../README.md) (the entry "Freeform, Rebuild Face"), [meownurbs.md](meownurbs.md) (the shared targets, the rule of continuity, the Vertex rule and open point 1 here), [subd.md](subd.md) (the four sides and the Coons map in lower crates, the shared manipulator), [nurbs-extension.md](nurbs-extension.md) (`extend` and `shrink` off, once the box map is built), [delete-and-patch.md](delete-and-patch.md) (merging Faces is not Freeform), [surface-features.md](surface-features.md) (the tab "Surfaces") and [variables.md](variables.md) (the driven numbers of the entries).
