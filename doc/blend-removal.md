# Recovering sharp Edges for a local edit

## Goal

An edit of a support of a round made by [Hollow](hollow.md) gives the same Body as editing the sharp supports and building the round with its offset radius. A rim at the far end of the wall keeps its shape wherever the edit leaves its supports and cuts unchanged.

## Principle

**Recover the unique arrangement of the surrounding Faces that closes the gap and contains the sharp paths required by the removed blends.** Each path lies between the two Faces recorded for its Edge. The surviving portions of the boundary, their orientation and the incidences of the paths constrain one another. Two ends share a sharp Vertex exactly where the recovered paths end at the same Vertex. A common Vertex of the trimmed blends alone does not establish that incidence.

**Keep only exposed regions after the edit.** A support or a section contributes a Face only over a region of positive area. A shared Curve or Point contributes incidence only where it bounds retained regions. This rule applies both when [local face operations](local-face-operations.md#rounds-and-chamfers) rebuild rounds and when an offset reaches their centres.

## Construction for a rounded pocket

When removing a whole layer cannot produce an edit, recover the sharp cavity independently of the rim. The floor is planar and moves to a parallel plane. Each Lane of its one Loop meets a constant circular band with a plane on the other side. Two consecutive bands have a unique common spherical corner and the third band of that corner joins exactly the two neighbouring wall planes. The radii agree throughout. These incidences fix the ordered cycle of walls, without a search over triples of unrelated Faces.

Intersect consecutive walls with the new floor. Intersect them again with a temporary cap parallel to the floor, beyond the wall boxes by a ball radius. Build the resulting polyhedron as a positive solid. The three Edges at each floor Vertex inherit their sections and names from the corresponding bands and the Vertex gives its corner the name of the spherical joint. Round the Edges, discard the temporary cap and reverse the sheet. A failure to build a simple cycle or to round it leaves the original failure in force.

Delete the cavity from a working copy and extend the rim into the opening. The overlap serves only to place the cut inside both sheets. Start inside the radius to keep circular sections regular, halving the extension until the rim grows without a fold. The extension must exceed linear resolution. Imprint **both** sheets in one Boolean arrangement and keep the regions of each behind the other. The seams must close, both free boundaries must disappear and the result must be one solid without crossing Faces. Only this solid is copied back. Neither the cap nor the extended boundary is part of the finished Body.

For n wall planes, constructing the sharp tool takes O(n log n) time and O(n) auxiliary space. The remaining work is one Fillet, the extension of the rim and one Boolean arrangement on the two sheets. Extending the rim takes at most log₂(radius / linear resolution) trials. Ordinary edits that already rebuild incur none of these operations.

## Offsetting through the centres

A sheet of planar walls joined smoothly by circular cylindrical bands and spherical corners of one radius r has a limiting sheet at distance r towards the centres. Each Point p moves to p − r n for outward normal n. Incident normals must give the same image at every Vertex. Identify Vertices only along collapsing circular sections, then share a straight Edge between the images of the two contacts of each band. Require the remaining free Edges to be exactly the noncollapsed images of the rim.

| Inward thickness t | Wall and rim |
|---|---|
| t below r | Use the regular offset and ruled sides between the two Edge images |
| t at r within linear resolution | The planes of the limiting sheet are the inner walls. A straight rim Edge sweeps a quadrilateral, a circular section sweeps a sector |
| t above r | Continue the limiting sheet by t − r with the ordinary sheet offset. Discard internal Faces and sew the exposed sides along the Edges of the limiting sheet |

For rolling bands between curved walls the two contacts can cover different intervals of the same spine. A skew cut through a band leaves a short interval between its projected endpoints. Collapsing the whole section to a Point would break both adjacent walls.

1. Offset the surviving wall groups towards the centres. Each disappearing band must have exactly two distinct surviving neighbours. A band that goes on from it along the same spine disappears as well and is no neighbour: a round over several Edges is a chain of bands, each with its own pair of walls.
2. Knit the rims of the wall groups. Require one joined Edge per band between the expected pair of wall Faces. Check the multiset of pairs, including repeated pairs. The search intersects boundary Curves only. The final solid still undergoes topology and Face crossing checks.
3. Match each original rim Vertex by its offset along both incident normals. Require a unique image in tolerance and the same result from each side. Each oriented rim Edge must have one image between distinct matched Vertices, and every free Edge must be accounted for once. The exception is the end of a band square to its spine: every place of that section has the same centre, its image is that Vertex.
4. Use the same ruled side as for a regular offset between each Edge and its image, including a skew section and its short spine interval. The side of a square section is the sector about its centre, as for planar walls. A further offset beyond the centres still requires a valid continuation of the sharp sheet. A split corner on that sheet can prevent continuation.

For n rim Edges the Vertex index and correspondence maps occupy O(n) space. Building the index and maps costs O(n log n) plus the local candidate comparisons. Intersecting the rims costs one Curve intersection per candidate pair, quadratic in the worst case.

Both orientations and two-sided thicknesses use the same construction. A [smooth opening in Hollow](hollow.md#faces-that-vanish) has the same step Surfaces as the free rim in [Thicken](surface-features.md#offset-surface-and-thicken). When the ordinary solid offset loses a Surface there, Hollow opens the sheet and calls Thicken with the Hollow naming rule. A sharp cut retains its own boundary conditions. Unmatched contacts, a mixture of radii or an unclosed result leave the original failure in force.

The centre sheet takes O(n log n) time and O(n) working storage for n Lanes. Each retained side beyond it costs the usual sheet offset. Both new constructions use the same straight Edge and Lane builder for planar polygons.

## Cases

### What the image records

The existing rule for the offset of a solid applies before the next local edit. The record belongs to a construction. Surface shape alone supplies no record.

| Source and image | Record on the result |
|---|---|
| No source record, or no surviving image Face | No record to transfer |
| Identity image of a recorded Face | Keep its section or joint and the sides of contacts that survive, with the names of the images |
| Changed image of a section that is still the rolling ball between the images of its two supports | Record the radius of that ball, its two sides and the images of the Faces of its Edge. A cut at a cap can change the length without changing the section |
| Changed image of a corner or end Face that still closes the same incident bands as their joint | Keep that joint with the incident bands |
| Any other changed image, including a step that separates a round from a required contact | No inherited blend or contact sides on that image |

### Constraints on a closure

These rows apply together. Every boundary component contributes its own constraints, regardless of how many other components there are.

| Data at the gap | What a valid closure must contain |
|---|---|
| Surviving Edge reaches the gap | Its continuation or trimmed portion on the same Curve with the same two incident Faces and orientation |
| Entire Loop disappears into the gap | The boundary on its Face supplied by the new Edges, or the closure of the Loop on that Face where the existing skin rule allows it |
| A Face occurs more than once, or several Faces have the same oriented Surface | The order of all occurrences, joined where the skin merges coincident regions |
| Open run of a band | An oriented path between its recorded Faces, with ends on the recovered boundary or at junctions of the paths |
| Closed run or ring | A closed path between its recorded Faces, retaining the origin of a course where the course has one |
| Corner or end Face joins band ends | One common sharp Vertex for the ends that joint identifies |
| Ends touch on the blended Body with no recorded joint | The incidences given by the paths. Several Vertices and intervening Edges are possible |
| No band requires a path | Only the boundary and skin constraints apply |

### Decision over the complete set of candidates

| Distinct valid arrangements | Outcome |
|---|---|
| None, including a missing required support or an unclosable gap | Refuse removal and name the affected blend |
| Exactly one | Recover its sharp Edges and joints, then apply the edit and rebuild the blends under the existing rules |
| More than one | Refuse removal as ambiguous, independently of enumeration order |

An incomplete search cannot establish uniqueness. Propagate a failure if geometry or numerical uncertainty prevents that decision. Keep the existing distinction between a binding record and an optional reading of imported geometry.

### Exposed regions

| Extent of the exposed portion of a candidate Surface | Contribution to the result |
|---|---|
| One or more regions with area | Retain their oriented patches, bounded by the contacts and cuts. A sphere cut by a cap keeps the exposed patch even if an incident band is gone |
| Curves and isolated Points only, with at least one Curve of positive length | No Face. Retain the Edges and their Vertices required by the surviving patches |
| Isolated Points only | No Face or Edge. Retain the Vertices required by the surviving patches |
| Empty | No topology of its own. Close the adjacent patches on their mutual intersections |

| Condition after classifying the whole boundary | Decision |
|---|---|
| One valid oriented closure, all required contacts accounted for | Build it with the surviving names and validate the Body |
| No such closure or more than one, or a classification remains unresolved within tolerance | Fail with the affected objects. The input Body stays unchanged |

## Limits

The direct recovery uses one cycle of plane supports and spherical joints. Other arrangements still use the existing layer removal and patching algorithms. This implements the constrained construction above. A general search over arbitrary gaps with multiple Loops, repeated supports and different radii remains open. Its search space includes up to n(n − 1)/2 pairs and n(n − 1)(n − 2)/6 triples of n distinct Faces, potentially with multiple intersection branches.

Close to the ball radius r, but not at it, a wall over a round can still fail. The part of report 2026-12-27-210724 (r = 1 mm, a round over four Edges, thickened to the side of its centres) shows the range. The offset at a thickness t below r leaves rounds of the radius r − t, and beyond r the sharp sheet continues by t − r only. What is left there is a sliver, and no rule says yet when it counts as the limiting sheet itself.

| Thickness | Result |
|---|---|
| 0.2, 0.5, 0.9 mm | Builds |
| 0.95, 0.98, 0.99, 0.995, 0.999 mm | `Check.EdgeTooShort` |
| 0.9999 mm | `Operation.Thicken.SurfaceEnds` |
| 0.99999, 1.0 mm | Builds through the centres |
| 1.00001 mm | `Check.EdgeTooShort`, after 99 s in a debug build |
| 1.001 mm | `Operation.Thicken.SurfaceEnds` |
| 1.1, 1.5 mm | Builds |

## Verification

The unit tests compare offset records with rounds rebuilt on sharp supports, including a contact separated by a step. An independent volume integral checks a rounded square pocket below, at and beyond the point where its upright rounds disappear. Two perpendicular walls with a circular joint check the area of the strips, the sector and the overlap beyond the centre, for both sheet orientations and with material added on both sides.

The saved edit gives 46 Faces at a move of 5 mm, 45 at 5.15 mm, 44 at 5.25 mm and 43 at 5.5 and 6 mm. At 6 mm it has 107 Edges, 66 Vertices and volume 157396.344010 mm³. For the open walls Hollow and Thicken agree at 9, 10 and 11 mm. At 10 mm they give 28 Faces, 54 Edges, 28 Vertices and volume 184433.359953 mm³. At 11 mm they give 31 Faces, 63 Edges, 34 Vertices and volume 199626.221795 mm³.

## Observations on report 2026-12-20-211129

Hollow offsets the 10 mm rounds inward by 6 mm. The original Edit Face 5 added four step Faces, increasing the count from 46 to 50. In a diagnostic build that retained the 4 mm rounds, the edited wall brought all 30 connected blend Faces into one layer. Direct removal found two distinct Vertices for one grouped end. The patch saw three cycles with corners and five whole Loops at the same gap. The edit then failed with `Operation.Offset.BlendInTheWay`. The diagnostic changes were removed.

For the feasibility check, the 16 remaining planes and the expected incidences of their 28 triple intersections gave a sharp Body with 42 Edges. It passed the deep check and the check for crossing Faces. This construction establishes a candidate, without establishing uniqueness. With that input the edit reached the blend builder and failed with `CornerFailed` in the range check of a rolling corner. Each of the six orders of the three radius groups failed there.

For a straight side round, let u be its unit axis towards the rim and n the unit normal along which the inner end moves. At unchanged radius, the corner centre moves by d/(n · u) along the axis. The rotation about n leaves the end plane unchanged. Where the rim plane is perpendicular to u and the centre has distance L to it, the centre reaches it after a move of L(n · u).

| Distance L to the rim plane in the sharp construction | Move to reach the plane | Distance past the plane at the requested 6 mm move |
|---|---|---|
| 5.288269 mm | 5.131184 mm | 0.895413 mm |
| 6.841123 mm | 5.245331 mm | 0.984262 mm |

The two cylindrical bands cannot both retain their original runs. At a 1 mm move the inner and outer rounds alone rebuilt on the supplied sharp Body, but adding the rim rounds left an unclosed boundary.

## Observations on report 2026-12-20-210800

The same rounded extrusion was opened at nine Faces. The comparison sheet was made by deleting those Faces, then thickening behind it. These are measurements of the unmodified kernel.

| Inward thickness | Hollow | Thicken |
|---|---|---|
| 9 mm | 40 Faces, 78 Edges, 40 Vertices, volume 168620.002378 mm³ | Same counts and volume |
| 10 mm | `Operation.Offset.SurfaceEnds` | `Operation.Thicken.SurfaceEnds` |
| 11 mm | `Operation.Offset.SurfaceEnds` | `Operation.Thicken.SurfaceEnds` |

At 10 mm the 10 mm inner rounds lose their radius. The offset identifies 12 disappearing Faces. In Hollow, the gap has a cycle of 16 corners and one whole Loop. In Thicken, the four bands meeting the free boundary cannot enter the gap because a boundary Edge has no second Face. The two operations share the skin planner, but resolving the closed cycles alone leaves the boundary problem open.
