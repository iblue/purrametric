# Loft: what lies at the ends

Part of the goal [library-goal.md](library-goal.md). First reasons in the recorded run (`162733320`): `loft point section` 23, `loft startCondition` 16, `loft endCondition` 3, `loft addSections` 4, `MID_CAP_EDGE` of `opLoft` 11. Built are the point as a section and the edges of the caps; the conditions at the ends and `addSections` are described below and open.

## Goal

The kernel's loft builds what CADFS's loft builds at its ends: a section that is a point (the apex of a cone or a pyramid), and later the conditions on the derivative across the sections at the first and last section. Each of these is a parameter of the feature with protocol, file and UI; the translator only translates.

## Principle: a point is a section whose curve has shrunk to a point

Everything that holds for sections continues to hold for the point, with the curve Pⱼ(u) = A for every u:

- **Surface:** S(u, v) = Σⱼ Lⱼ(v) · Pⱼ(u) stays the same interpolation; the point contributes with its weight like every section. Between two sections it is, like every loft, linear in v, i.e. a cone over the piece of the other section with the apex A (over a segment a planar triangle, over a circle about an axis through A a circular cone).
- **Pole:** At the knot v_A of the point, S_u = 0: the u-line there is a pole, like the apex of a cone. The surface ends there (its domain), its normal there is the limit along the v-line into the pole (S_uv × S_v, with the sign of the side). The weights of the other sections vanish at v_A, so S_u = Π_A (v − v_A) · R(u, v) with R = Σⱼ Mⱼ(v) · Pⱼ′(u) and the divided weights Mⱼ = Lⱼ / Π_A (v − v_A); the normals lie in the cone of ±R × S_v, and over a range Mⱼ lies in the intersection of two enclosures: the quotient of the ranges (far from the pole) and the mean value Lⱼ⁽ᵐ⁾(ξ)/m! over the hull of the range and the poles (m points; near the pole). This way the loft checks the regularity of its side faces up to the apex without excluding a strip.
- **Matching:** A point has a loop without area; every piece of the section next to it runs into it. It is not split, has no corner at which the matching starts, and needs none. Its position counts for the course (the direction of the loft at the section next to it runs from the centroid to the point) and for the knots (the chord from the centroid of the neighbor to the point), like the centroid of a section.
- **Topology:** The side edges of all pieces end in one vertex, the apex; at the end of the point there is no copy of the section and no cap (its area is zero). A side face has no edge there, its loop closes at the apex ([`SideLoops::Apex`] of the product, like the side face of a tapered extrusion up to the apex); a ring (a circle against the point) has only the copy of its section and no side edge, hence also no vertex at the apex: its surface closes there in the pole, like a cone from a revolution. Between two points a side face has only its two side edges, a ring no loop.
- **Orientation:** The rules of the product read the direction of the section and S_v at a section that has a curve. The reference section is the first section that is not a point; the same rules hold for it as before for the first.

## Cases

| Case | Result | Follows from |
|---|---|---|
| region → point, two sections | cone or pyramid; one cap, one apex | surface linear in v, pole at the point |
| point → region | the same, the cap at the end | symmetric, reference section is the region |
| point → region → … → region | smooth transition, apex at the start | interpolation in v unchanged |
| point → region(s) → point | spindle, two apexes, no cap | two poles; divided weight with m = 2 |
| segment + point (two sections) | planar triangle | as a point set the plane, folded like two segments in one plane |
| circle + point on its axis (two sections) | circular cone | as a point set the revolution of the segment from the circle to the apex, folded like two circles about one axis |
| circle + point beside the axis, ellipse, spline | oblique cone as a loft surface with pole | no analytic case |
| region with holes next to a point | error `HolesToPoint` | a point has one loop; holes would close in the same apex, not manifold |
| point in the plane of the section next to it | error `PointTooNear` | like `TooShort` between two sections |
| point between two sections | not provided (CADFS allows points only at the start and end) | pole in the interior: the body would hang on a point |
| point with guide curves | parameter error `PointWithGuides` (open) | the guide would have to end in the apex; the guided surface model knows no pole |
| point with open contours (surface from curves) | parameter error `PointBesideOpenSections` (open) | a fan of triangles; not in the library |
| connections (`connections`) | each connection has one point per section with a curve; at the point it is the point | the point has only one place |

The point is a `PointChoice`: the origin, a vertex of a body or a point of a sketch (e.g. the center of a circle or the end of a line). CADFS names it in `sheetProfilesArray` as the first or last entry with a query on a `VERTEX`.

## Conditions at the ends (open)

`startCondition`/`endCondition` with `startMagnitude`/`endMagnitude`: `NORMAL_TO_PROFILE` (16 + 10 programs), `TANGENT_TO_PROFILE` (4 + 6), `MATCH_CURVATURE` (1). About ten of the 19 parts have only `NORMAL_TO_PROFILE`.

Observed on 00780250 (circle r = 8.75 on Top, rectangle 20 × 3 at 20 mm height, `endCondition` `NORMAL_TO_PROFILE`, `endMagnitude` 1): the side faces of the reference are cubic in v with one Bézier segment (knots (0, 1)). At the rectangle the second-to-last control point lies exactly in the direction of the normal below the last one, at a distance of 20/3 mm: S_t = 3 · (P₃ − P₂) = 20 mm · n, i.e. the magnitude 1 times the distance of the sections (here also the chord between the centroids). At the circle without a condition P₁ lies in the middle of P₀ and P₂: S_tt = 0, the natural end. This fits the principle of the kernel's interpolation: with v as chord length the condition is S_v = m · n (n the normal of the plane of the section in the direction of the loft), an end without a condition stays natural (Lⱼ″ = 0), and the weights become cubic even between two sections. Whether the length is the chord between the centroids or the distance of the planes is decided only by a part whose centroids are offset sideways.

What the construction costs: `LoftBlend` with clamped ends (a row of the first instead of the second derivative in the system of equations) and per condition a weight function H with H(vⱼ) = 0, H′ = 1 at the end; the surface gets the term H(v) · T(u), which every enclosure (box, derivatives, normal cone, higher bounds) and the guided surface must carry along. `TANGENT_TO_PROFILE` additionally needs the faces next to a section that is a face of the model (T(u) tangent to them), `MATCH_CURVATURE` the second derivative.

## Edges of the caps (`MID_CAP_EDGE`), sections in the interior

`MID_CAP_EDGE` of `opLoft` (11) names the edge of a section on a side face: `capPos` is the index of the section among those of the program (0, 1, 2, 3 occur), the original set data name the side face as for `SWEPT_FACE` (the entities per section, or the entity and its neighbors in the loop). In all eleven parts it is the first or the last section, i.e. the edge between the side face and the cap there: `Start` for the first, `End` for the last. This is how the translator translates the query (`Builder::loft_cap_edge` in `kernel/crates/testing/src/translator.rs`); a section in between is not supported, because the kernel's side faces continue there without an edge, and an end in a point has no cap.

`addSections` with `spine` and `sectionCount` (4) are intermediate sections along a spine, not a loft through more than two sections; open.

## Measurement

Run on the branch (`162733320` and this change) over the 23 parts with `loft point section`: 20 correct. Remaining: 00183899 (`a true dependency on makeQuery INTERSECT`), 00421556 (`vertex query makeQuery INTERSECT`), 00500604 (reference not readable, `Nurbs … Singular`). CADFS always names the only cap of a loft with a point `isStart: true`, even if the point is the first section (00306695); the translator reads the cap at the sketch of its section. `MID_CAP_EDGE` of `opLoft`: 5 of 11 correct; remaining 00014088 (`Fillet 5` `TooBig`), 00170898 (`Fillet 2` `Overflow`), 00032003 and 00826610 (`MERGE`), 00327696 (`loft startCondition`), 00728372 (`SWEPT_EDGE`). No regression: 76 of 76 correct parts with loft, 300 of 300 of a sample of correct parts, 160 of 160 of a sample of the original run (60 with loft).
