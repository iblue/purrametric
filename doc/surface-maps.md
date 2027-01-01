# The maps of the surface: curvature, stripes, draft

The curvature map, the zebra stripes, the isophotes and the draft analysis are there to judge a Surface. This document says what they show at a pixel, how exact it is and what it costs. The meshes they are drawn on are described in [tessellation.md](tessellation.md), the tools in [features.md](features.md).

## Goal

**What a map shows at a pixel is the value of the Surface there, within a tolerance that is not visible, on every Face, whatever the display mesh.** A wave in the map is a wave of the Surface.

A display mesh cannot give that by itself. Its triangles follow a chord and an angle: a Surface may lie within the chord of a triangle while its curvature runs up and down several times across it. Values at the corners of the triangles, laid linearly between them, turn such a triangle into a facet of the map, and the map shows the triangles.

## Rule

**The triangles of the mesh stay what is drawn. Each carries values of the Surface, laid out as densely as the quantity needs there. The kernel evaluates the values and decides the density; the shader looks them up.**

- **Quantity:** the principal curvatures (k1, k2) for the curvature map, the unit normal out of the material for stripes, isophotes and draft. The five quantities the curvature map colours by are computed from (k1, k2) at the pixel.
- **Level** of a triangle: the number m of parts its sides are divided into, one of 0, 1, 2, 4, 8, 16. They cut it into m² small triangles. A triangle has values at the corners and at the middles of the sides of its small triangles, (2m + 1)·(m + 1) in all; level 0 is one value for the whole triangle.
- **Between the nodes** the value is the quadratic through the six nodes of the small triangle the pixel lies in.
- **Place of a node:** the foot of the node, a point of the flat triangle, on the Surface. The parameters (u, v) laid between those of the corners would be another place: they run unevenly over a triangle, and the difference showed as a wave of its own.

The first level at which the quadratics miss the quantity by no more than the tolerance is the level of the triangle. The miss is measured at the nodes of the next level, on the Surface; a factor covers what lies between those (the largest there is for a cubic error). It is an estimate, not a proof.

## Tolerances

| Map | Tolerance | Why it is not visible |
|---|---|---|
| Curvature | 1/500 of the range of colours, for each of the five quantities over its automatic range, and over a fixed range as well if one is set | about two steps of an 8-bit channel along the ramp |
| Stripes, isophotes, draft | 0.0003 rad (a minute of arc) for the normal | a three-hundredth of a stripe with 16 stripes; a draft is asked for in tenths of a degree |

A curvature map is asked for again when a fixed range is set, because a narrow range needs denser values.

## Cases

| Case | What happens |
|---|---|
| Plane, cylinder, sphere under curvature; plane under normals | constant by their type: level 0, one value per triangle, no evaluation of the triangles |
| Any other triangle on which the quantity does not change visibly | level 0 |
| Analytic Surface | the foot in closed form |
| Every other Surface | at most two steps on the tangent plane from the laid (u, v), until the next step is shorter than 1/5000 of the side the point lies on; a step that does not come nearer is not taken |
| Foot beyond the end of the Surface or of the Face's mesh | held in the box of the (u, v) of the mesh: beside an Edge at the end of the Surface the value is that of the end |
| Pole, apex of a cone | the Surface has no tangent plane: the laid (u, v) is kept, and the value is the limit the kernel gives at a pole |
| Seam of a periodic Surface | the foot may leave the box of the mesh around the period, so a triangle at the seam has the values of every other |
| Side between two triangles of a Face | both lay its points from the same corner and get the same numbers bit for bit |
| Edge between two Faces | both take their values at the feet of the same points. Where the Faces join with equal curvature, the colours meet; a jump there is one of the model |
| Kink or jump of the quantity inside a triangle | no level reproduces it; the triangle ends at level 16, where the kink is blurred over a sixteenth of the triangle |
| More than 2²¹ values in one answer | the values go first where each takes away most: to the triangles with the largest mean miss times area, divided by the values their next level has more. They rise in rounds, a level at a time and whatever level they are at; in a round those rise that reach a quarter of the largest quotient, and what has risen is judged anew. The choice depends on the errors alone, not on the order of the Faces. Every triangle has at least level 1 |
| Faces whose values do not fit the largest texture of the device, or belong to another mesh | grey under curvature; stripes and draft fall back to the normals of the mesh |
| Surface of a SubD cage while it is edited, previews | no values: stripes and draft by the normals of the mesh, no curvature map |

## Where the limit is reached

On a very large part the limit of 2²¹ values does not suffice for the tolerance on every triangle. The app does not say so. What holds then: the values at the nodes are those of the Surface, every triangle that needs more than one value has at least the six of level 1, and what is laid between them misses by more than the tolerance on the triangles that stayed behind. The values are spent so that the least is missed over the whole area.

Measured on 25 bodies from cages (1,350 NURBS Faces, 175,836 triangles at a chord of 0.1 mm), at six random places per triangle, each counted by the area it stands for:

| | Tolerance | Mean | 95 % of the area | 99 % of the area | Worst place | Area beyond the tolerance |
|---|---|---|---|---|---|---|
| Curvature, share of the range | 0.2 % | 0.03 % | 0.22 % | 0.42 % | 1.6 % | 6 % |
| Normal | 0.3 mrad | 0.17 mrad | 1.0 mrad | 2.5 mrad | 3.5 mrad | 14 % |

A normal off by 3.5 mrad moves one of 16 stripes by a thirtieth of its width. Two other orders were measured on the same part and miss more: level by level for all triangles together, which leaves nothing for the few that need the high levels (normals 1.5 mrad in the mean, 18 mrad at worst), and by the error alone without the number of values it takes (0.21 mrad and 10 mrad).

The curvature map can be asked for the selected Faces alone, and then spends all values on them.

## The automatic range

The automatic range of a quantity goes from the 5th to the 95th percentile of the area of the Faces shown that is not flat (the larger principal curvature above 1e-6 per mm in size; for the Gaussian curvature both). Flat area has no share in it: a part that is mostly planes would otherwise get a range next to nothing, in which every curved Face has the colour of an end. A quantity that is zero wherever the part is curved (the Gaussian curvature of a cylinder) and a part without curved area get a fixed range.

## In the application

- The UI asks for the values of the meshes it shows (`CurvatureMap`, `NormalMap`), and again when these change. It computes no value itself.
- The viewer writes them into two textures, a record per triangle and the nodes of all, and the fragment shader reads six nodes per pixel. The place in the triangle is one the triangle covers (`centroid`): the middle of a pixel at a side may lie beyond it, and on a triangle narrower than a pixel the weights of the corners there, brought back into the triangle, name a place many pixels away along the side.
- While an answer is awaited the values shown before stay, so changing the range or the selection does not blank the map.
- A zoom brings finer meshes, and values belong to the triangles of one mesh. The view keeps the meshes it shows, with their values, until the values of the finer ones are there, and then takes both in one frame. So no Face is grey after a zoom; for that moment its rim is as coarse as before. The store marks the change: `viewsShape` counts the changes of the views that are more than other meshes of the same objects, and every answer is kept with the views and the number it came with.
- After a change of the model the new shape is shown at once. The Faces whose meshes stayed keep their values, the changed ones have none until their answer: grey under curvature, the normals of the mesh under stripes and draft. An old value is never drawn on a new mesh.

## Costs

- **Evaluations:** at a triangle that ends at level m the nodes of level 2m, each once (15 at least), with up to three evaluations of the derivatives per node, mostly two.
- **Size of the answer:** a byte per triangle and 8 bytes (curvature) or 12 bytes (normal) per node.
- **Largest answer:** 2²¹ nodes, 16 MiB or 24 MiB.

Measured with an optimized build on a machine that did other work beside it; the CPU time is the sum over the threads.

| Part | Faces | Triangles | Curvature | Normals |
|---|---|---|---|---|
| a loft closed by two filled Surfaces | 14 | 942 | 0.11 s, 0.23 s CPU, 345 kB | 0.05 s, 0.10 s CPU, 253 kB |
| 25 bodies from cages, all NURBS | 1,350 | 175,836 | 1.5 s, 15.1 s CPU, 16.6 MB (limit reached) | 0.9 s, 7.3 s CPU, 24.7 MB (limit reached) |

