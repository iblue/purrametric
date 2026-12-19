# C1 splines

A proposal, not implemented. It awaits a decision; until then the kernel divides every Face on such a spline ([spline kinks](spline-kinks.md)). A Curve is divided only at the [joints of its shape](spline-kinks.md#joints-of-the-shape).

## Goal

The kernel holds a B-spline whose inner knots have the multiplicity degree − 1 as one Curve or one Surface: it is tangent continuous there, and its curvature may jump. A Face of a file on such a Surface stays one Face. The file that led here ([the boundary of an imported file](step-boundaries.md)) has 364 Faces; divided at the double knots it has 1654.

## Principle

**A Curve or Surface is C^(j−1) across each joint it reports, where j is the order of the joint.** The kernel has this concept already: `SingularityKind::Joint(order)`, with `C2_JOINT_ORDER` = 3 and `C1_JOINT_ORDER` = 2, and a NURBS reports the order p − m + 1 for a knot of multiplicity m of its degree p. Joints of order 2 occur today on lofts, guided lofts, straight surfaces and every offset of a NURBS. The invariant of `KnotVector` (inner multiplicity at most p − 2) only keeps a NURBS from having them. Relaxed to p − 1, a NURBS has j ≥ 2 everywhere, and three rules say what every reader of a joint does:

1. **Bounds.** A bound of the derivatives of order k over a range or a region is finite in a direction only if no joint of an order below k lies strictly inside it.
2. **Sides.** A derivative of an order at or above j, taken at a joint, is taken from the side the caller works on: toward the inside of the Face for an evaluation on a Lane or at the end of a range, per pair of sides for a classification of a point.
3. **Splitting.** An algorithm that needs the derivatives up to order k to be continuous divides its range at the joints of an order up to k and works per side.

The rule for offsets (k = 1) and the one that limits the exact patches (k = 3) are instances of rule 3. The invariant of a Face becomes: G1 inside, and the curvature jumps only along lines the Surface reports. A crease stays an Edge.

### Cases

| Joint of a NURBS | Order | Held as |
|---|---|---|
| a knot of multiplicity up to p − 2 | 3 or more | as today |
| a knot of multiplicity p − 1 | 2 | one Curve or Surface, with the joint reported; curvature from a side |
| a knot of multiplicity p whose two sides have the same tangent direction | 1 by the parameter, G1 in space | divided as today; reparametrized to order 2 where the tangents differ only in length (an open point of its own) |
| a knot of multiplicity p with a kink | 1 | divided as today: a crease is an Edge |
| a direction that closes with its ends clamped and meets itself smoothly | 2 at the seam | periodic over its range, with the seam a joint of order 2 |

## What depends on C2 today

Found by an audit that read the code and ran nothing; ✔ marks what the audit read a second time, and only the first entry (the bounds) was read once more for this document. Each is a place that is correct only because no NURBS has a joint of order 2.

- **The bounds of the third derivatives ✔.** `Nurbs::hodograph_bounds` and `NurbsSurface::higher_derivative_bounds` set only the bound of the highest order to infinity where a range spans several pieces. With a joint of order 2 inside, the bound of the third derivatives stays finite and is too small, and every certificate built on it (the Taylor patches and segments of the approximation, the second-derivative bounds, the derivative enclosures of a Curve, the root patch of a patch tree, the ribbon and crest certificates, and every type built on NURBS curves) can exclude a region that holds an intersection. Branches would be missed without a failure. Rule 1 repairs it; `StraightSurface` follows it already. For the cubics of today nothing changes.
- **The joints of a curve on a surface ✔.** `Curve::joints` reports for a `Curve::Surface` the ends of the spans of its PCurve with `C2_JOINT_ORDER`, and not the places where it crosses a joint line of its Surface. Sweeps, extrusions and lofts read their singularities from it.
- **No evaluation from a side.** `KnotVector::span` takes the interval after a knot. Under C2 that affects third derivatives only; under C1 every curvature taken at a knot. Decisions on one curvature value: how the curves of a sketch leave a node (the order of tangent curves, and with it the regions) ✔, the convexity of an Edge in `pm-oriented-geometry` ✔ and what reads it (blend, arrangement, solid offset, free-form), and the classification of a touch in the surface intersection, the curve intersections and the lower envelope.
- **A crease inside a side Face of a sweep ✔.** The sweep checks for creases only at the joints between the pieces of its path; a joint of order 2 inside a piece of a path with twist gives a crease inside one Face.
- **The curvature-continuous fillet ✔.** Its cross section is built from the curvature of the support at the spring point, so where a spring crosses a joint of order 2 the section jumps, and with it the surface.
- **The contact curves of a rolling ball.** Derived, not measured: the curvature map of the support jumps at the joint, so a spring that crosses it obliquely has a corner in its tangent. The fit of the blend consults no joints of the supports and converges only linearly there.

Correct but slower or nearer to a limit: the nodes of a traced intersection on a kink line (one 2-jet per node), the fits of PCurves across such lines (`Surface::breaks_at_kinks` acts at order 1 only), the quadrature of the area sensitivity, offsets (a joint of order 1 wherever the base has one of order 2), crests that run along a joint, geodesics.

Promises that rest on the type today and would have to be kept by their producers: the knots of a sketch spline and its editing, the rule of the feature curves that every place where the curve is not C2 is a joint between pieces (`SplineData::chain`), the free-form feature, the continuity analysis, which looks only across Edges, and the file of a part, which an older kernel could not open with such knots.

Not read in depth: the caps, the rebuild and the stitching of the blend, the drafted surface, Move Face, the extension, the planar faces and the building of a loft; the meeting, the surface relation and the face-face intersection; the readers of the bounds of lofts, sweeps and extrusions inside `pm-geometry`.

## Stages

1. This document with its table, signed off.
2. Rule 1 with the texts of the contracts. Neutral for every NURBS of today.
3. Evaluation from a side; the joints of a curve on a surface; the curvature jumps of a chain from `Curve::joints`.
4. The producers keep their own promises: the sketch, the chain of a feature curve, the free-form feature, the division of a sweep path, the curvature-continuous fillet.
5. The invariant of `KnotVector` admits p − 1 for what a file gives, with a constructor of its own; `KnotVector::new` stays strict for every producer of the kernel. A direction that closes with clamped ends becomes periodic. Knot removal within the resolution stays, so that there are fewer joints. Measured on the samples of [spline kinks](spline-kinks.md).
6. Cost: two jets per node on a kink line, breaks in the fit of a blend, breaks of the PCurves.

Stage 2 is the one that must not be skipped: without it the failure is a missed intersection that no test may show.

## Alternatives

| Alternative | What it does | Why not, or when |
|---|---|---|
| Smooth at import | Each double knot becomes two simple knots a little apart, within the tolerance; as many control points, a local change | The type and every promise stay, and the 364 Faces. It changes the geometry of the file within the tolerance, leaves narrow steep spans at which algorithms refine as at a joint, and does nothing for the joints of order 2 the kernel has already or for the curves derived from such Surfaces. The fallback if the stages above are refused |
| Keep dividing | The state of today, made fast | 1654 Faces, with the Edges between them smooth: every later operation pays for them, and the names and the display show them. The division at a true kink stays in any case |
| One Face over several patches | Composite topology | Every algorithm would have to know composite Faces |
| A second spline type | C1 splines beside `NurbsSurface` | Two implementations of one thing; the order of a joint as data does the same |
| A global C2 fit | The Surface is fitted anew | Changes the geometry more than smoothing and needs many spans |

## Open points

- Whether the oblique crossing of a spring makes the fit of a blend fail or only grow was not measured.
- A knot of multiplicity p that is G1 in space (the tangents differ in length only) is divided today and would be under this proposal; reparametrizing it would remove more cuts.

## Measurements

The file: one solid, 364 Faces, 38 of them on a Surface with knots of a multiplicity above degree − 2.

| What | Measured |
|---|---|
| double knots of the Surfaces that knot removal takes away within a distance | 406 within 10⁻⁵ mm, 173 more within 10⁻⁴, 260 more within 10⁻³, 114 more within 10⁻², 54 more within 10⁻¹, 2 more within 1 mm: most are real jumps of the curvature |
| knots of multiplicity 3 (27 of Surfaces, 1064 of Curves) | every one comes down to a double knot within 10⁻⁵ mm |
| the import with the invariant relaxed to p − 1, in an experiment that is not in the repository | no cut: 364 Faces, 1095 Edges, 731 Vertices, read in 2.6 s |
| the full check of that Body | 8 findings: 2 Edges below their minimum size, and 6 at two circular Edges whose PCurve ran the other way around a Surface that closes with clamped ends; 4 closed Edges on B-spline curves had their Vertex inside the range of the curve |
| the same file divided at the double knots | 1654 Faces, 4692 Edges, 3038 Vertices before the joining of what lies below the minimum size |
