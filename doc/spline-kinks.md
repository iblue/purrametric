# Splines with kinks from STEP

## Goal

The STEP reader reads every B-spline curve and surface of a file, even if an inner knot has a multiplicity above degree − 2 that cannot be removed (a jump in curvature or a kink). Until now the reader rejected such splines (`Nurbs(…, Multiplicity(…))`), except for surfaces with kinks along v whose other direction is open. Starting point (run of 2026-11-22, `ed7844fd1`): 53 references of the prepared programs with `Multiplicity` and 7 with `a bound that closes over a kink`; in the original models 704 and 84.

| Group | prepared | original |
|---|---|---|
| surface, kinks along u, u open | 19 | 54 |
| surface, kinks along u, u closed | 15 | 24 |
| surface, kinks in u and v | 9 | 7 |
| surface, kinks along v, u closed | 0 | 1 |
| curve (edge) | 9 | 619 |
| closed, clamped, kinks inside (`a bound that closes over a kink`) | 7 | 84 |

## Principle

The kernel holds every NURBS as C2 (invariant of `KnotVector`). A spline of a file with a knot of too high multiplicity that remains after `repaired_knots` is therefore held as **pieces between these knots**, in each direction and likewise for curves. The pieces keep the parameters of the file.

1. **Pieces of a direction.** A direction (the only one of a curve, u or v of a surface) with such a knot in the interior of its range k_p … k_n is split at each such knot; each piece is the spline over its range, clamped (`clamp_ends`). If the direction is a **ring** (the file calls it closed, and every line of the spline over its range ends where it begins, in the unclamped as in the clamped form), it is also split at its seam, the start of its range: the last piece ends where the first begins. One single function (`Cut`) splits curves and both directions of a surface.
2. **Curves.** A curve is split only at the kinks that are part of its shape, see [joints of the shape](#joints-of-the-shape). An edge on a curve with such kinks becomes one edge per piece it passes through, with a new vertex at each kink in the interior of its range. Kinks outside its range and at its vertices do not count.
3. **Surfaces.** A surface with kinks becomes a grid of patches. A face on it is split successively per direction with kinks, each time by the same rule: the edges of its bounds get vertices where they cross a kink line; each lane belongs to the strip in which it lies, and if it lies on a kink line, to the strip to its left, on which the face lies; the lanes of a strip are closed into loops via edges along the kink lines. First the face is split into strips between the kink lines of the first direction, then each strip between those of the second. A kink line of the first direction crosses those of the second; an edge along it is an edge on a curve with kinks and is split at these corners according to rule 2. After that the corners lie as vertices on the boundaries of the strips, and the second split finds them like any other vertex on a kink line.
4. **Order.** A kink line runs along the other direction. If that is a ring without a kink, the kink line would be a loop without a vertex; that is rejected. If it has kinks as well, the ring is split first: its kink lines run along the open direction, and the kink lines of the second split are confined to a strip of the ring and have ends. If both directions are rings, that is rejected.
5. **Position on a kink.** A vertex within the largest local tolerance (`MAX_LOCAL_TOL`) of a kink line lies on it, and an intersection within this tolerance of the foot point of a vertex on its curve is that vertex: the import gives a vertex of the file that lies that far beside its edges and faces a tolerance of its own, and two vertices lying closer together would bound an edge shorter than an edge may be.
6. **Reach of a kink.** A crossing counts only within half the width of the narrower strip beside the kink. Even for a ring of two strips this excludes the opposite side.

A crossing requires samples on opposite sides at linear resolution. A sample within resolution gives no side. An Edge that only approaches a kink at its endpoint therefore adds no cut. Test whether a Lane follows a kink on the Curve itself at this same resolution. The larger Vertex tolerance of rule 5 identifies adjoining ends. A cut between chains can end only at a chain start that has no incoming Lane in that strip.

### Joints of the shape

A system that fits a curve by cubics through points and tangents, e.g. the intersection of two surfaces, writes a knot of multiplicity 2 or 3 at every point. At each one the curvature jumps a little and the speed of the parameter much more. Neither is part of the shape: the curve stands for a smooth one within the accuracy of the file. Split at each of these knots, one edge of the file becomes dozens, and every later operation pays for them.

**Rule: a joint between two pieces of a curve stays if it is part of the shape, and goes if one C2 cubic follows the pieces on both sides within the linear resolution** (`GeometricAlgorithmsChain::smoothed`). The cubic runs by arc length through the ends of all spans between two joints that stay, with the directions of the curve at its two ends.

- It is compared by the distance of the curves, each point to its foot on the other, not at equal parameters. How fast a curve runs does not count.
- It has no knots but those of the file. At a real jump of the curvature it therefore departs by about the jump times the square of the span, and the joint stays. A fit that refined its spans would round every such jump off.
- A joint at which the directions differ (angle times length, the rule of `ChainPiece::joint_with`) or the pieces do not meet is a corner and stays without a fit.
- Where the cubic departs, the joint with the largest departure among its neighbours stays, and the parts on both sides are tried again.

Knot removal (`repaired_knots`) comes first and is exact for a knot that was merely inserted: the spline keeps its degree and its parameters. It cannot see a smooth shape under an uneven speed, as it compares control points.

| Curve of the file | Result |
|---|---|
| fitted by cubics, smooth, open | one curve |
| fitted by cubics, smooth, closed | one periodic curve, without a joint at the seam |
| lines and arcs joined tangentially, each written as several spans | one curve per line and arc |
| a corner, or pieces that do not meet | a joint there |
| closed, its only such joint at its seam | one curve from the seam around to it; an edge across the seam gets a vertex there |
| closed, a joint elsewhere | split there and at the seam |
| spans too long for the curvature of the curve, so that its cubics lie farther than the linear resolution from any C2 cubic on its knots | split where they do |

Surfaces are not smoothed: rule 3 splits a face at every kink that remains. Holding such surfaces whole is the proposal of [C1 splines](c1-splines.md).

### Cases

| Case | Result | Follows from |
|---|---|---|
| surface, kinks in one direction, the other open | one strip per piece | 1, 3 |
| surface, kinks in both directions, both open | first u, then v | 1, 3 |
| surface, kinks in both directions, one a ring | the ring first | 1, 3, 4 |
| surface, kinks in one direction, the other a ring without a kink | rejected (`Unsupported`) | 4 |
| surface, both directions rings with kinks | rejected (`Unsupported`) | 4 |
| ring of the unclamped form, seam too multiple (Hermite ring) | the seam splits | 1 |
| ring of the unclamped form, seam smooth, kinks inside | the seam splits too, one edge across a smooth place | 1 |
| clamped direction, called closed, ends coincide | ring, the seam splits | 1 |
| clamped direction, called closed, ends separate | open | 1 |
| unclamped, called closed, ends separate | open over its range | 1 |
| ring with a kink only at the seam, no kink inside | no cut: the spline over its range, whose ends meet (`spline_knots`, as before) | 1 |
| edge on a curve with kinks that are part of its shape | one edge per piece passed through | 2 |
| edge on a curve whose kinks are none of its shape | one edge | 2 |
| kink within the largest local tolerance of the foot point of a vertex | no new vertex | 2, 5 |
| edge of the file along a kink line (e.g. the seam edge of a clamped ring) | lane to the strip to its left | 3 |
| edge along a kink line of the first direction that crosses kinks of the second | one edge per patch | 2, 3 |
| ring of two strips | vertices opposite do not count as at the kink | 6 |
| knot value repeated in the list, multiplicities together above degree + 1 | `Malformed` (before: panic in `remove_knot`) | – |

## Cost of finding crossings

The distance between the boxes of an Edge and a kink piece bounds their separation from below. Skip a kink only when all its pieces are out of reach. In a search for a nearest piece or patch, skip only boxes farther away than the best projection by more than linear resolution. Ties still visit the candidates in their original order.

On the native 64-bit build the temporary storage adds a 48-byte box per patch and per kink piece and a 240-byte `PreparedCurve` per kink piece. Its span data are allocated on first use and shared across successive projections. For S strips and P kink pieces the worst case per Edge is unchanged at O(S · P) projections for sampling, plus refinement of crossings. The extra map of open starts needs O(L) space and O(L log L) work for L Lanes in a strip.

## Measurement

Samples, comparison with the results on main (`kernel/library/results`, `kernel/library/original/results`):

| Sample | before | after |
|---|---|---|
| prepared: the 109 ReferenceFailed | 109 ReferenceFailed | 46 Correct, 7 Built, 55 ReferenceFailed, 1 Timeout |
| prepared: 300 Correct, 100 Built (random) | 300 Correct, 100 Built | unchanged, 0 regressions |
| original: 250 ReferenceFailed with kink (random from 788) | 250 ReferenceFailed | 200 Correct, 22 Built, 27 ReferenceFailed, 1 Timeout |
| original: 150 Correct (random) | 150 Correct | unchanged, 0 regressions |

Of the 60 references of the prepared programs with a kink, 51 read; of those 44 are Correct and 7 Built (volume or number of bodies differ; for 00748216 the read volume of the reference agrees with the STL of the original model, the deviation is in the build). Remaining:

- `kinks of a B-spline across a closed direction` (00265262): rule 4, rejected.
- Curves lying farther than `MAX_LOCAL_TOL` beside their faces (00029066, 00037756) and degree-2 curves with a piece of 1% of the range before a kink (00804302, 00827381, 00583654: `EdgeTooShort`, `OutOfTolerance`); the new vertex at the kink lies on the curve of the file, not on the intersection of the kink line with the other face.
- A patch whose regularity cannot be proven (00295205, `Singular`), a fit that does not converge (00499333), the area sensitivity (00297350), a timeout (00061147).

The changes to the detection of crossings and to the assembly of the strips were measured together with the rules of [the boundary of an imported file](step-boundaries.md), by the library run over 10,000 parts of the prepared programs before and after: no part left Correct or Built, and nine of the 58 references that failed to read now read (see there).

## Open points

What the import makes of the Edges and Vertices of a file, and of those this division adds, is in [the boundary of an imported file](step-boundaries.md): their tolerances up to 10⁻² mm, and the joining of what lies below the minimum size. The proposal to hold a spline that is only C1 whole instead of dividing its Faces is [C1 splines](c1-splines.md).

- The vertex at which an edge between two faces crosses a kink line lies on the curve of the file. If that deviates by more than `MAX_LOCAL_TOL` from the surface with kinks, the import replaces the curve with the intersection of the surfaces, but does not find it through the new vertex. The vertex belongs on the intersection of the kink line with the surface of the other face (3 parts of the sample).
- A kink line that closes (the other direction a ring without a kink) would need a closed edge with a vertex lying on no bound; rejected.
- The 7 Built of the prepared programs are not checked against an independent volume of the reference (the STL of the original model deviates in geometry for 4 of them).
