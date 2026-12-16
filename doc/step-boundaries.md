# The boundary of an imported file

Implemented ahead of its sign-off, to open one file; the rules below are a proposal until they are signed off.

## Goal

A solid or a sheet that a file of another system describes within its own accuracy becomes a valid Body of the kernel: with the Faces, Edges and Vertices the file states, in a World that is modelled on, and with the full check passed. A file that describes no Body within that accuracy fails with the object and the distance.

## Principle

**The Surfaces of a file are its shape; its Edges and Vertices say where the Faces meet.** The curve a file states for an Edge and the point it states for a Vertex are what its system computed for that meeting: fitted to the accuracy of its exporter, written with a seam where its topology has one, sometimes ended a little before the Vertex. The import takes the incidence as the file states it and makes of every curve and point what the kernel holds at such a meeting. Four rules follow, each one that the kernel already has for the Bodies it builds itself:

1. **Lanes: a slit bounds nothing.** Every use of an Edge by a bound is a Lane with its own PCurve, and every Loop is a chain in the parameter plane (`align_loop`), which puts each Lane at its place up to whole periods. An Edge whose two Lanes then lie in one Loop at one place of the Face is a slit (`EdgeRef::is_slit`): the Face lies on both sides of it. No Body of the kernel keeps a slit (`World::remove_slit`, as after a Boolean), so the import removes it, and the Loop falls into the boundaries the slit joined. This is the seam another system writes along a periodic Face.
2. **Edges: the meeting of two Faces is their intersection.** The curve of the file stays where it lies on its Faces within `MAX_LOCAL_TOL`. Otherwise the Edge gets the intersection of the Surfaces of its two Faces through its Vertices, where that is a curve between them near the curve of the file (`MAX_CURVE_APPROXIMATION`); it is sought in a region that holds the curve and the Vertices, so that a curve that ends before its Vertex is continued by the intersection. Where the Faces have no such intersection (they touch along the Edge), the curve of the file stays, with the distance as the tolerance of the Edge.
3. **Tolerances: what a file joins within the minimum size of the model is joined.** An Edge carries what it deviates from its Faces and a Vertex what it deviates from its Edges, up to `MAX_IMPORT_TOL` = `MIN_FEATURE_FACTOR` · `MAX_LOCAL_TOL` = 10⁻² mm, the smallest feature the model holds at its largest tolerance. Farther apart, the file would describe a detail of its own, and the import fails. The World that holds such a Body admits its tolerances, and only as far as the Body needs (`World::raise_tolerance_bound`, also for a copy into another World). The bound of a World says what it stores; an operation keeps what it creates within `MAX_LOCAL_TOL` in every World, and fails where it would need more.
4. **Minimum size: what is smaller than its tolerance allows is joined.** An Edge shorter than the minimum size at its tolerance (`MIN_FEATURE_FACTOR` times the largest tolerance of the Edge and its Vertices, the rule of the full check) is no Edge at the accuracy of its file: its two Vertices are one, in the middle between them (`World::contract_edge`). A Face with two sides that are one Edge (one Loop of two Lanes on two Edges that lie on each other within the sum of their largest tolerances) bounds no area: the Face goes, and its two Edges become one, as after a blend (`close_empty_faces`); the Edge that stays is measured anew on the Face it now bounds. Repeated until nothing is left to join; every step removes an Edge.

The order is that of the rules: Lanes and slits while the Faces are built, the geometry of the Edges before them, the tolerances once every Face stands, the minimum size last, on the measured tolerances.

### Cases

Uses of an Edge by the bounds of the Faces (rule 1):

| Uses | Result |
|---|---|
| once in a Face | an ordinary Lane |
| twice in one Loop, in opposite directions, at one place (the seam of a cylinder, a cone, a torus, a sphere, a periodic spline) | slit, removed: between two rims it leaves both rims as Loops; ending inside the Face it goes with its tip; alone it leaves the Face without a Loop (a whole sphere written with a seam between its poles) |
| twice in two Loops of one Face (a ring that winds around a Surface periodic in both directions) | stays: it bounds the Face twice |
| twice in one Loop at two places (a Surface that closes without a period, e.g. a clamped spline whose ends meet) | refused (`ImportError::Seam`): the fit gives one place of the curve on the Surface, see the open points |
| twice in one Loop at one place, the Edge closed (the two seams of a whole torus) | refused (`ImportError::Seam`): `World::remove_slit` takes an Edge with two Vertices |
| twice in the same direction, or more than twice, in one Face | refused (`ImportError::Seam`): no boundary of a Face |
| more than twice over all Faces (three Faces at an Edge) | refused (`ImportError::NonManifold`): no boundary of a solid or a sheet |

Geometry of an Edge (rule 2), by the deviation d of the curve of the file from its Faces and of its Vertices from the curve:

| The file | Result |
|---|---|
| d ≤ `MAX_LOCAL_TOL` | the curve of the file, tolerance d |
| d > `MAX_LOCAL_TOL`, the Faces intersect in a curve between the Vertices within `MAX_CURVE_APPROXIMATION` of the curve of the file | the intersection, tolerance what it deviates |
| the curve of the file ends before a Vertex that lies on both Surfaces | the intersection, which runs on to the Vertex |
| d ≤ `MAX_IMPORT_TOL`, no such intersection (Faces that touch along the Edge, with a gap between their Surfaces) | the curve of the file, tolerance d |
| d > `MAX_IMPORT_TOL`, no such intersection | fails (`OutOfTolerance`, `VertexOffCurve`) |

Minimum size (rule 4):

| What the file holds | Result |
|---|---|
| an Edge of at least its minimum size | stays |
| an open Edge below it, in Loops that hold other Edges | contracted: one Vertex in the middle, with the tolerance that covers the ends of every curve at either |
| a ring, a closed Edge, an Edge that is a Loop alone, or one whose joined Vertex would need more than `MAX_IMPORT_TOL` | stays; the full check reports it (`EdgeTooShort`) and the import fails |
| a Face with one Loop of two Lanes whose Edges lie on each other within the sum of their largest tolerances | removed; the Edge with the smaller ID stays, gets the Lane of the Face across the other one, laid onto that Surface (in closed form, else fitted), and carries what it then deviates, up to `MAX_IMPORT_TOL` |
| such a Face whose Edges lie farther apart (a lens), or whose Edge would need more | stays |

### Cost

Rule 1: one PCurve per Face and Edge as before; a walk of its Loop per slit. Rule 2: per Edge off its Faces an intersection through its Vertices, as before, with two projections more per Vertex for the region. Rule 3: nothing beyond the measurements the import made already. Rule 4: per pass the length of the Edges a chord does not prove long enough; per contracted Edge the Loops of its Lanes; per Face of two Lanes two measurements of the distance of two curves, and per joined one a closed form or a fit of a PCurve.

## Open points

- **An Edge at two places of a Surface that closes without a period.** The import fits one PCurve per Edge and Face, at the place a projection finds. A Lane along the closing line of such a Surface (a clamped spline whose ends meet, as the writer of the kernel writes the side of an extruded closed spline) may belong at the other end of the range. The place of every Lane follows from the chain of its Loop; `align_loop` moves by periods only. Until it also moves a Lane on a closing line by the width of the range, such a seam is refused.
- **A closed slit.** A whole torus written with its two seams has two closed Edges, each twice in its one Loop. Removing one leaves the other as a winding ring, which the kernel holds; `World::remove_slit` asks for two Vertices. Refused until a file needs it.
- **Operations on a Body with tolerances above `MAX_LOCAL_TOL`.** An operation that needs more than `MAX_LOCAL_TOL` for what it creates at such an Edge or Vertex fails (`ToleranceExceeded`), as it does on a Body of the kernel; away from them the Body is modelled on as any other. Whether an operation may keep the tolerance its input carries is a decision of its own. Checked for the Boolean only.
- **The uncertainty a file states.** A STEP file names the uncertainty of its lengths; the file that led here names 10⁻² mm, which is `MAX_IMPORT_TOL`. The import does not read it: the bound is the same for every file.
- **Splines the kernel holds only in pieces.** Every Face on a C1 spline is divided at its double knots ([spline kinks](spline-kinks.md)); the Edges and Vertices this adds lie on curves of the file and carry their distance from the Surfaces as tolerances, and three of the five Faces of two sides below came from it. The proposal to hold such splines whole is [C1 splines](c1-splines.md).

## Measurements

The file that led here is a holder exported by another system (AP214, 3.5 MB, stated uncertainty 10⁻² mm): one solid, 364 Faces, 1095 Edges, 731 Vertices.

| What | Measured |
|---|---|
| Faces with a seam (rule 1) | 12, all cylinders, each seam a line between two rims |
| Edges whose curve lies more than `MAX_LOCAL_TOL` off its Faces, of the 1095 of the file | 94, up to 8.1 · 10⁻³ mm |
| of those, between Faces that touch (the sine of the angle between their normals below 10⁻³ somewhere along the Edge) | 49, with gaps between the two Surfaces of up to 4.4 · 10⁻³ mm: no curve lies within `MAX_LOCAL_TOL` of both Faces |
| a curve that ends before its Vertex (rule 2) | one, 7.8 · 10⁻² mm short; the Vertex lies on both Surfaces within 10⁻¹³ mm. Without the Vertices in the region the import fails with `VertexOffCurve` at that distance |
| Faces below the minimum size (rule 4) | two needles of three sides, 1.5 mm long and 2.9 · 10⁻³ mm wide at their base, at Vertices that lie up to 7.4 · 10⁻⁴ mm off the ends of their curves |
| after the division at the double knots | 1654 Faces, 4692 Edges, 3038 Vertices |
| joined by the rules | 12 seams removed, 4 Edges contracted (the bases of the two needles and two pieces the division left), 5 Faces of two sides closed (the two needles and three between a line of the division and an Edge of the file; the one measured is 1.4 · 10⁻⁵ mm wide) |
| the Body the import builds | 1649 Faces, 4671 Edges, 3034 Vertices, the full check passed, every Face tessellated |
| its tolerances | Edges: 4136 at the linear resolution, 243 up to 10⁻⁴ mm, 196 up to 10⁻³ mm, 96 above (the largest 8.1 · 10⁻³ mm); Vertices: 2801, 92, 103 and 38 (the largest 5.1 · 10⁻³ mm) |
| its volume | 496 733.6 mm³ |
| a Boolean with a box | where the box meets Edges within `MAX_LOCAL_TOL` only: union, difference and intersection in 0.2 s, their volumes consistent to 10⁻² mm³; where it cuts an Edge above `MAX_LOCAL_TOL`: `ToleranceExceeded` with the tolerance needed (1.6 · 10⁻³ and 3.7 · 10⁻³ mm in two places) |
| time of the import | the feature with its naming and its full check: 4.9 s in the profile of the tests; before, the reader took 19 s and then refused the file |
| in the app, against the debug server on a machine busy with other work | the command Import STEP: 9.3 s until the preview shows (a request of 3.6 MB, a reply of 11 MB of meshes for 1649 Faces) and 8.9 s more to apply it, which reads the file anew |
| what the view shows | the lines of the division on the free-form Faces: the Edges between the pieces of one Surface are drawn, smooth as they are |

The library run over 10,000 parts of the prepared programs, each compared with its STEP reference, before and after these rules and the changes to the division at double knots:

| Outcome | before | after |
|---|---|---|
| Correct | 8586 | 8594 |
| Built | 176 | 177 |
| ReferenceFailed | 58 | 49 |
| every other outcome | 1180 | 1180 |

No part left Correct or Built. The nine references that now read: one with a seam (`Seam`), four with an Edge below its minimum size (1.3 · 10⁻⁵ to 2.5 · 10⁻³ mm, `EdgeTooShort`), four that failed with `Fit`. Eight of them are Correct; for one the part built from its program has another volume than the reference. The sum of the times of the parts fell from 1438 s to 1263 s.
