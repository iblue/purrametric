# The tessellation

Status: signed off by the user as a whole and built; the rule of the shape that the signed-off design had was taken out again by the user's decision once it was measured ([Decisions](#decisions)). The text describes the tessellator as it is built. Where the build departs from the text that was signed off, [Changed while building](#changed-while-building) says so. The tessellator this one replaced is called the tessellator before; its measurements are under [Measurements](#measurements).

This document is the whole design of the tessellator: how the Faces of a Body become meshes of triangles that meet at their Edges. It covers every stage, so that it can be read without the code. The seam of a periodic Surface, which the tessellator before cut into the triangulation, does not exist in this one. What the STL export builds on the meshes is in [stl-export.md](stl-export.md).

## Goal

1. **The quality.** Every triangle lies within the chord of its Surface, and the normals of the Surface across it differ by at most the angle, as before. Chord and angle are the two numbers of the quality; the application chooses them.
2. **As few triangles as the quality allows.** A triangle is as long in every direction as the quality allows there. Where a Surface is straight in one direction (a cylinder, a cone, an extrusion, a blend along a straight Edge), its triangles run from rim to rim, as before: nothing bounds how much longer than wide such a triangle is.
3. **The shape the points allow.** The triangulation is Delaunay in the chart of the Face, which gives the triangles the best shape their points allow. No point is put for the shape of a triangle: a plane is the triangulation of its rim, with as few triangles as its rim has points, and a triangle is as stretched as the rim makes it. A sphere has rings of triangles of one size.
4. **No line of the parametrization in the mesh.** A seam is where the parameter plane of a periodic Surface is cut open; the Surface has no line there. So the triangulation has no side for a seam and no Edge a sample for one, on any periodic Surface, and the triangles of a Face in space do not depend on where its period begins.
5. **Speed.** The time of a mesh is the time of its points. On a Surface with a distance in closed form nothing is evaluated for a decision. On every other Surface a point of the mesh costs one evaluation, a side one or two, a triangle one or two, and nothing is iterated.
6. **The same mesh as a value.** A Face delivers what it delivered before (`FaceMesh`), the meshes of two Faces meet at their Edge point by point, the result is a function of the Faces alone (the same on every machine, with any number of threads, from scratch or by an update), and an update tessellates only what a change can reach.

## Terms

- **Quality:** the chord (the largest deviation of the mesh from a Surface and of a polyline from a Curve, in mm) and the angle (the largest angle between the normals at the ends of a side, in rad).
- **Foot** of a point of the mesh: the place of the Surface nearest to it. The quality is judged at feet: how far the point lies from the Surface there, and the normal of the Surface there.
- **Step** along a direction of normal curvature κ: the longest side the quality allows there, as a length along the Surface. Two bounds, the shorter of which holds: the arc whose chord lies the chord of the quality from it at its middle, 2·arccos(1 − chord·κ) / κ, which is √(8·chord / κ) where the chord is small against the radius; and the arc whose ends' normals differ by the angle, angle / κ, but no shorter than the chord of the quality, because a side no longer than the chord meets the angle anyway. So a curvature at one place (a kink of a guide, a radius below the chord) asks for no side shorter than the chord. A direction without curvature has no step: a side along it may be as long as the Face. Around a direction in which the Surface closes a step is at most a quarter of the period.
- **Stretch** of a triangle: its longest side over its height on that side. An equilateral triangle has 2/√3 ≈ 1.155, half a square 2. The measurements give it; no rule of the tessellator bounds it.
- **Chart:** the plane a Face is triangulated in. It maps (u, v) so that an angle in it is the angle on the Surface, with the direction of the longer step compressed by the ratio of the steps, so that a circle in it is as long on the Surface in each direction as the step there; the Delaunay criterion is taken in it. A direction without a step is compressed so that the Face is one step of the other direction long. On a plane and a sphere nothing is compressed. In a direction in which the Surface closes, the chart repeats with the period.
- **Period and sheet:** a Surface that closes in a direction has a period P there: (u + P, v) is the point (u, v). The parameter plane then holds the Face once per period; these copies of the Face are its sheets. A cylinder, a cone and a sphere close around their axis, a torus around its axis and around its tube; a blend, a sweep, a loft or a NURBS Surface can close as well.
- **Rim:** the sides of the chains of the Loops of a Face. A side on a Lane runs between two neighbouring samples of the Edge of the Lane. A side of the mesh lies along a pole or along the end of the domain and belongs to the Face alone. There is no side along a seam.
- **Samples** of an Edge: the parameters of its Curve at which every Face at the Edge has a point. A **halving** adds the sample at the middle of the parameters of two neighbouring samples.
- **Lattice:** rows of points on the Surface, placed by the steps without measuring.
- **Group:** Faces joined by Edges that carry requests: halvings, or a finer chord. A Face whose Edges carry none is a group of its own.

## Rule

**The quality gives every Face its steps. A Face is the constrained Delaunay triangulation, in its chart, of its rim and of the points of its lattice, refined until every triangle meets the quality. A side of the rim is treated as any other side, with one difference: where the refinement would put a point on it, the side is halved; a side of the mesh at once, a side on a Lane through its Edge, for every Face at that Edge. A Surface that closes around a period is triangulated as it closes: the triangulation has no side and the Edges have no sample for a seam.**

What follows from it:

- The types of Surface differ in three things: its steps and chart, its lattice, and how the foot of a point of the mesh is found, in closed form or by measuring. That is the handler of the type, a module of its own. Everything else is one implementation: the Edges, the rim, the triangulation, the refinement, the rounds, the mesh.
- The samples of an Edge are those its Curve needs and those its Faces ask for. There is no separate rule for what a Face needs along an Edge: a side on a Lane that misses the quality of its Face is halved like every other side.
- A plane has no steps and no lattice, and nothing to refine: every triangle of its points lies in it. Its mesh is the constrained Delaunay triangulation of its rim, and its Edges are sampled as their Curves need.
- The lattice is the special case of the refinement on a Surface whose steps are known: it places at once the points the refinement would arrive at one by one. The refinement then works only where the lattice and the rim meet.
- A periodic Surface is triangulated on the Surface as it is, not on a band cut out of its parameter plane. The seam appears only where the mesh is written with one (u, v) per point: there the triangles that reach across the line where the period begins take copies of their corners beyond it. That cut follows sides the triangulation has anyway.
- A cylinder, a cone and an extrusion need no point inside: every side along a ruling lies on the Surface, so the rim supplies every point, and the triangulation in the chart of the steps is the strip from rim to rim.

## The stages

| Stage | What it does | Against the tessellator before |
|---|---|---|
| 1. [The samples of an Edge](#1-the-samples-of-an-edge) | the polyline of every Edge, shared by its Faces | what a Face needs along an Edge is asked by the rule, not probed ahead |
| 2. [The rim of a Face](#2-the-rim-of-a-face) | the chains of the Loops in (u, v), closed along poles and the ends of the domain | no cut at a seam: a Loop around a period closes on the next sheet |
| 3. [The handler](#3-the-handler-of-a-surface) | steps, lattice and foot of the type of Surface | new: one module per type |
| 4. [The triangulation](#4-the-triangulation) | the constrained Delaunay triangulation of the rim and the lattice, periodic where the Surface is | periodic; new operations; the bookkeeping direct |
| 5. [The refinement](#5-the-refinement) | points for the quality | replaced |
| 6. [The rounds](#6-the-rounds) | halvings of the Edges, taken by every Face at them | new |
| 7. [The mesh of a Face](#7-the-mesh-of-a-face) | points, normals, triangles, polylines of the Lanes, copies | the copies along a period are made when the mesh is written, not by the triangulation |

## 1 The samples of an Edge

An Edge is sampled once for all Faces at it, so that their meshes meet at it point by point.

- **By its Curve:** chords that deviate from the Curve by at most the chord, tangents of neighbouring samples at most the angle apart, a sample at every boundary between two spans of the Curve.
- **Next to a Vertex:** a sample that lies in the ball of the Vertex, or on another Edge of the same Face at that Vertex, is left out; the Vertex is its point. Decided per Edge, so that every Face at it keeps the same samples.
- **By its Faces.** Before triangulation each Face asks for the halvings by which every side on its Lanes meets the same quality as any other side and follows the Lane in the chart ([The rounds](#6-the-rounds)). The triangulation uses the straight segment between the samples in the chart as its rim. To check it, the Face maps the midpoint of that segment back to (u, v) and evaluates the Surface there. The point must lie within the chord of the segment in space. Even a Lane straight in both (u, v) and space can bend in the chart, letting triangles reach past the Edge. On a plane the chart is affine and the check always passes. The Face checks both halves of each split in the same round.
- **Where two Lanes lie closer than the chord,** their polylines may cross. A finer chord alone does not always end that: beside a point where two Edges touch, or a Vertex they leave in one direction, there is at every chord a place where they lie closer still. So the Face first asks for its Lanes to be **matched**: along a stretch where two Lanes run beside each other within four chords and at less than about 14° to each other, every sample of one gets a sample of the other across from it. The sides between two such pairs do not cross where the Curves do not. Two samples across from each other within the tolerances of their Edges are one point of the Face. If the polylines still cross, the Face asks for half the chord with its Lanes matched, and again, down to half the smallest size of a feature, where the Loops of a valid Face cannot cross. An Edge is sampled at the finest chord its Faces ask for.

  | Polylines of a Face | Next |
  |---|---|
  | do not cross | the Face stays as it is |
  | cross, its Lanes not matched | its Lanes matched, at the same chord |
  | cross, its Lanes matched | half the chord, its Lanes matched |
  | cross at half the smallest size of a feature, its Lanes matched | the Face is not valid |
- **Where a Loop turns over at the chord,** the same steps are taken. Two Edges that lie closer than the chord can change places without a crossing: one has a sample or a Vertex between its ends that lies beyond the straight side of the other, and the triangle between them lies right of every Lane instead of left. A Face asks for the next step if it lies right of a side of its rim and not left of it.
- **Where two Edges have one side,** the Face has no triangle between them. A Face narrower than the chord between two Edges that are both straight as far as the chord tells (a sliver a Boolean leaves between two Curves from one Vertex to another) has the points of its Lanes and no triangle there. Its neighbours meet along that side, so the mesh of the Body stays closed. That is no reason for a finer chord: the mesh lies within the chord of the Face, and more triangles would show nothing. If an Edge of it gets a sample later, from the Face across it, the Face is triangulated anew with all its samples, because the triangulation has no triangle from which to lead the side.
- **No sample for a seam.** The triangulation has no seam ([The rim of a Face](#2-the-rim-of-a-face)), so no Loop gets a sample where one would cross it.

The region the mass properties integrate over keeps samples of its own, by the Curve alone: it needs neither the quality of a mesh nor a shape.

## 2 The rim of a Face

The chain of every Loop in (u, v), run so that the Face lies left, with one point per Vertex.

Nothing is cut. A Loop that winds around a period is a chain that closes on the next sheet: its last side ends at its first point one period on. A Loop that does not wind is a closed chain, the same on every sheet. The triangulation is periodic ([The triangulation](#4-the-triangulation)) and takes both as they are. The tessellator before cut a Face whose Loops wind around a periodic Surface open along a line across it, gave every Loop a sample where the line crossed it, and closed the band along the two copies of the line; the line showed in the mesh as a chain of sides and on the Edges as samples no Curve asked for.

| Face | Its rim |
|---|---|
| Loops that do not wind (a plane, a patch of any Surface) | closed chains |
| Loops that wind around a period (the circles of a cylinder) | chains that close one period on |
| a Loop passes a pole (the apex of a cone, a pole of a sphere) | besides its Lanes a side along the pole, from the (u, v) at which one Lane arrives to the one at which the next leaves |
| no Loop closes the Face on one side (a cap of a sphere over its pole, a strip that reaches the end of its Surface) | a ring of sides along the pole or the end of the domain there, around the period in four pieces |
| no Loop at all (a whole sphere, a whole torus) | a sphere: the rings along its two poles; a torus: none |

The sides along a pole and along the end of the domain are sides of the mesh. The region the mass properties integrate over is built from the same chains and the same triangulation, so it has no seam either.

## 3 The handler of a Surface

A handler gives the things by which the types differ. The directions are the two parameter directions; on the first five types they are the directions of the principal curvatures, on the others the steps are estimates and the quality judged at the feet is the judge.

| Surface | Steps | Lattice | The foot of a point of the mesh |
|---|---|---|---|
| Plane | none | none | not asked: every triangle of its points lies in it |
| Cylinder, radius r | around: h(1/r); along the axis: none | none | closed form |
| Cone, half angle α | around: h(cos α / ρ) at the radius ρ; along a generator: none | none; at the apex the fan the rim gives | closed form |
| Sphere, radius ρ | h(1/ρ) in every direction | rings of latitude | closed form, and the facet where it lies farthest from the sphere: at the centre of the circle through its corners |
| Torus, radii R and r | about the tube: h(1/r); about the axis: h(\|cos v\| / (R + r·cos v)), none on the two circles where that vanishes | circles of the tube | closed form on a ring torus (R > r); measured otherwise |
| Extrusion | along the profile: h of the curvature of the profile seen along the direction; along the direction: none | none | measured |
| Blend | about a cross section: h(1/r(u)); along the guide: h of the curvature along it, none along a straight guide | none | measured |
| Sweep | along the profile and along the spine, from the curvatures along the parameter lines | none | measured |
| Loft, GuidedLoft | from the curvatures along the parameter lines | none | measured |
| NURBS | from the curvatures along the parameter lines | none | measured |
| Offset | those of its own curvatures (κ / (1 − d·κ) at the distance d from its base) | that of its base | closed form where its base has one, else measured |
| Straight | those of its base inside its box; none along the continuation beside it | that of its base inside its box | measured |

**The steps and the chart** are found for every type by one implementation, from what the geometry gives for a region of a Surface: the lengths and the largest normal curvatures along its parameter lines, and its conformal chart. The chart of the steps is that chart with the direction of the longer step compressed. The chart keeps the lengths of the Surface, so that a triangle has in it the angles it has on the Surface, with two exceptions. Towards a pole a conformal chart shrinks the Surface without end; within a circle about a pole, its zone, the chart takes the lines around the pole as long as that circle, so that the triangles inside it fan into the pole. The radius of the zone is the height of the largest triangle with equal sides the quality allows, ¾ of a step (its sides are √3/2 of a step): the first ring of triangles around the pole lies on its rim, about six of them, and inside lie only the triangles that meet at the pole. The circle is the one of the tangent cone at the pole: its radius times the rate at which the lines around the pole grow with the distance from it (1 on a sphere, the sine of the half angle at the apex of a cone). And a parameter line across the Face that is shorter than the chord is taken as long as the chord: a Face that narrow is below what the quality resolves.

**The quality at a foot.** A side meets the quality if the middle of its chord lies within the chord of the Surface and the normals at its ends differ by at most the angle; a side no longer than the chord meets the angle anyway. A triangle meets it if its sides do, the centre of its facet lies within the chord of the Surface, the normal at each of its corners lies within the angle of the normal at the foot of that centre, and its facet faces as the Surface at that foot within the angle; the normals count only for a triangle longer than the chord, the facet only for one wider than the chord. This is what the tessellator before judged.

The foot is what makes the judgement independent of the parametrization. A chord of the circle on top of the tube of a thin torus (R = 100, r = 1, 20 long) cuts 0.5 inside the circle; the Surface over the middle of its parameters is the top of the tube, with the normal of both its ends, but the middle of the chord lies over the flank of the tube, where the normal has turned by nearly half a radian. And a chord of a small circle of latitude near the pole of a nearly flat cap lies far beside the Surface over the middle of its parameters and nowhere far from the Surface.

- **In closed form** (a cylinder, a cone, a sphere, a ring torus, and an offset of one): the distance of a point from the Surface and its gradient, the normal at the foot. Nothing is evaluated.
- **Measured:** one step from the middle in (u, v) of the corners the point lies between. The Surface is evaluated there with its first derivatives. Where the point of the mesh lies beside the point of the Surface there, along the Surface, by more than the accuracy of a foot (a hundredth of the chord), the Surface is evaluated once more at the place its first derivatives lead to, and the foot is taken there: the distance is the height of the point over the Surface along the normal there. Nothing is iterated; the tessellator before sought the foot by Newton. For a side, which needs no normal at its foot, the point of the Surface over its middle bounds the distance from above: within the chord it settles the side with one evaluation.

**The lattice.** Its rows run along the direction of the shorter step. With κ₁ the curvature along the rows and κ₂ the one across them, the points of a row lie min(√(6·chord / κ₁), angle / κ₁) apart, the rows √3/2 times min(√(6·chord / κ₂), angle / κ₂), every other row shifted by half a point. These are the triangles that are equilateral where both curvatures are scaled to one, with the deviation at their centre at the chord: the largest triangles that meet the quality. The 6 stands where the step of a single side has an 8, because a triangle deviates most at the centre of the circle through its corners, by 4/3 of what its sides do. A lattice is laid at 0.95 of these distances: a triangle at exactly the largest size meets the quality or misses it by the terms the steps leave out (of the order of the square of the angle a side spans) and by rounding, and every one that misses is split.

The rows divide the extent of the Face across them into equal parts, so that a rim along a parameter line is a row. They are put from the outermost inward, the two ends first and then the middle of every gap: a row put between two rows that are there displaces only the triangles between them, where rows put one after the other displace, with every point, the long triangles that reach to the far side of the Face. A row around a period closes on itself: its points divide the whole period into equal parts, at least four, and it knows no seam. Where the Face has a rim, the first point of a row is placed from the rim (the first point of its first chain), not from where the period begins, so that the mesh does not depend on the parametrization; a whole sphere or torus has nothing else to place it from and turns with it. A point of the lattice is left out where it lies outside the Face, and where it comes nearer than half the distance of the points of its row to a point of the mesh or to a side of the rim: nearer, the triangle between the two were less than half as high as the triangles of the lattice are wide, and nothing mends it afterwards. A direction without a step has no rows: the Face is one triangle long in it.

On a sphere the number of points of a ring falls with its length, and about six triangles meet at a pole. Two neighbouring rings have different numbers of points, so a triangle between them has its third corner anywhere over its base: its triangles range from equilateral to right-angled (a smallest angle between 60° and 41°), and the rings are as fine as the right-angled one needs, 0.87 of the distances above.

The types with a measured foot have no lattice: their curvature varies over a Face, and a lattice by its largest value puts more points than the refinement alone. A blend that passes a hole has there many times the curvature of the rest of it; measured on such a Face, the lattice took 85 times the triangles of the refinement alone ([Measurements](#measurements)). The rule holds either way.

## 4 The triangulation

The constrained Delaunay triangulation of the polygons in the chart of the steps, with exact predicates, so that the result is a function of the input on every platform. One implementation for a plane, for a plane that closes around one period and for one that closes around two.

- **Direct bookkeeping.** A triangle knows, per side, the triangle across it and the index of the side there. The split of a triangle, the split of a side and the flip are written directly on that. Two sides may join the same two vertices, and a triangle may have one vertex at two corners, as around a period with few points.
- **Periodic.** Where the Surface closes around a period, a vertex is one point on every sheet, and a triangle names for each of its corners the sheet it takes it from. A side may join two sheets like any other side; none is kept for a seam. The triangulation rounds the coordinates along a direction that closes, and the period itself, to whole multiples of one step, the 2⁵⁰th part of the power of two below the period (a relative step of about 10⁻¹⁵, far below the parameter resolution), so that a point one period on is exact in the numbers of the machine and every predicate decides the same on every sheet. Where one direction closes, the triangulation starts between two rings of three points beyond the rim, as the triangulation of a plane starts from a triangle around its points, and what lies inside the Face is decided from beyond them as in the plane. A Face that closes in both directions (a whole torus, a torus with holes) starts from two triangles at its first point and decides the inside from the side of its Loops on which the Face lies.
- **The order of the points.** The points of the polygons are inserted in rounds, the first of a point or two and each further one about twice as many, each spread evenly over the input, and within a round along a Hilbert curve over the box of the input (the biased randomized insertion order of Amenta, Choi and Rote). The points inserted so far are then everywhere about as dense as the input, so that a point flips a few sides, and each point lies near the one before it, so that the walk to it is short. Inserted as the polygons list them, a long side is complete before the side opposite it has a point, and every point of the second side takes over, flip by flip, the fan of triangles of the point before it ([Measurements](#measurements)). The vertices keep the numbers of the order in which the polygons list them.
- **Every side opposite a new vertex is checked.** A flip around a new vertex makes two triangles, and the side opposite the vertex in each is checked in turn. Where the plane closes and a flip joins the vertex to itself a period on, the vertex is a corner of one triangle twice, and the side opposite each of the two corners is checked. With the first point of a strip alone between the two rings beyond the rim, that is the usual case.
- **Sides of the polygons** are put in by flips: the sides a new side crosses are flipped out of its way, and the sides that makes are flipped back to the Delaunay criterion.
- **A number per side.** A side carries a number that its owner keeps for it, from both of its triangles, for as long as the side joins its two ends: through every insertion that leaves it alone and through the flips and splits of the triangles at it. A side that a flip takes away is gone with its number. The refinement keeps the error of a side there, so that a side is measured once and found without a search.
- **A point on a side at a given place,** not only at the middle: for the rows of a lattice that end on a side along a pole or along the end of the domain.
- **A side on a Lane through a new sample.** The sample lies on the Curve, beside the chord. The side becomes the two sides through the sample, and what lies between them and the chord changes sides of the rim: from the triangle on the Face's side of the new sides, every triangle takes its side across the sides the polygons hold. A point of the mesh that lay between the chord and the Lane lies beyond the Face from then on and is left out of its mesh. A point exactly on one of the two new sides would be a point of the Lane its Edge does not know: the Face then asks for half the chord, as where two Loops cross.
- **Rows without a search.** Where a Face closes around one direction and its rim is two chains, each once around the period on one parameter line (the two circles of a mantle, a circle and a pole of a cap, the two poles of a whole sphere), the triangulation is not found by search: the rows of the rim and of the lattice are joined pair by pair, and the sides between them flipped to the Delaunay criterion. A special case of the search, tested against it: the same triangles, but for the diagonal chosen among four points on one circle.

A point of the lattice is found from its neighbour in the row, a new sample of a Lane from the triangle of its side: by the straight way from a corner of that triangle. A corner is a point of the triangle in the numbers of the machine, which no point inside a triangle a few roundings high need be (between two Lanes that run along one parameter line within the rounding of each other); the way turns about the corner to the triangle it leaves the corner through, crosses side after side, and starts anew at every vertex it passes through, so that the triangle it ends in holds the point. About a vertex it turns the short way round, and the other way where a side of a polygon lies in the short one: it is held back only where neither is free.

## 5 The refinement

The refinement looks at every triangle the triangulation changed and decides by this table. A triangle that matches no row stays. The first row that matches decides.

| Triangle | Point | Where the point falls | What happens |
|---|---|---|---|
| misses the quality | the middle of its side that misses the quality most; if none of its sides does, of its longest side | on a side inside the Face | put |
| | | on a side of the rim | the side is halved |
| meets the quality and is turned against the Surface, and the middle of its longest side turns it back | the middle of its longest side | on a side inside the Face | put |
| | | on a side of the rim | the side is halved |

- **The rim first.** Before any triangle is looked at, every side of the rim meets the quality: a side on a Lane by the halvings its Face asks of its Edge before it is triangulated ([The rounds](#6-the-rounds)), a side of the mesh by halving it at once, after the lattice has put the ends of its rows on it. Without this a side of the rim that misses the quality stays for as long as its triangle has a side that misses it more, and it has one for ever: the middles of the sides from its ends to the third corner come nearer and nearer to it, and none of them lies on it.
- **A turned triangle.** Three samples of the rim that lie nearly on one line of the chart span a plane that may stand at any angle to the Surface, though each of their sides lies within the chord of it: seen along the normals, the middle one can lie on the other side of the line through the others than in the chart, because a line of the chart is no straight line on the Surface. Such a triangle meets the quality and lies folded over its neighbours. It is judged by its height over its longest side, seen along the mean of the normals at its corners, against the linear resolution: below it the triangle has no side. The middle of its longest side is put only where both triangles it makes of it face as the Surface does, beyond the resolution, and where it makes no fold at a side of the rim across that side. A triangle this does not mend stays: on a Face as narrow as the chords of its rim are high, every further point makes a fold beside the one it takes away, and the refinement would only end at the most points of a mesh.
- **A side around a period.** A side that spans more than a quarter of a period misses the quality whatever the chord. A quarter turn keeps the chord of a side within 11 % of the arc it spans, so that the length of a side measures what it spans and its middle lies near the Surface it stands for; the chord of half a turn is a diameter, and a whole turn has no length. So every chain and every row around a period comes to at least four points by the rule that halves any side.
- **Halving a side.** A side of the mesh is halved at once. A side on a Lane is halved through its Edge ([The rounds](#6-the-rounds)); its triangle waits for the next round.
- **A side is measured once.** The error of a side depends on its two ends alone, so it is kept with the side in the triangulation ([The triangulation](#4-the-triangulation)), found from either of its triangles and dropped with the side. A side with an end on a pole is measured each time: its (u, v) there comes from the rest of its triangle.
- **A plane is not refined.** Every side and every triangle of a plane meets the quality, so nothing is judged there, no triangle waits, and no point is put. A special case of the table, with the same mesh, and tested against it.
- **Nothing waits while the triangulation is begun:** the rim, the lattice and the halvings of the sides of the mesh are done first, and then every triangle waits once. A triangle that an insertion writes several times (a flip writes into the places it has just freed) waits once.
- **The order.** The triangles that miss the quality, the longest side in space first; equal ones by the number of the triangle. The mesh is a function of the Face and its samples.
- **A side along a pole** is one point of the Surface and has no length. Its two ends are the pole seen from two directions, each with the normal the Surface has there; it meets the quality if those normals differ by at most the angle, whatever its length. About the pole of a sphere they are one normal and the side stays; about the apex of a cone the points on the pole come as close as the normal turns, so that every triangle of the fan finds the pole near its own direction.
- **A point on a pole** has the normal the Surface gives there as a limit, not the one of S_u × S_v: within the resolution of a pole that product has the direction of a rounding, and a rounding beyond the pole the opposite one.
- **A point on a side of the mesh** keeps the coordinate at which that side lies. A side of the mesh lies along a parameter line (a pole, the end of the Surface), and the chart gives that coordinate back only to its rounding: beyond a pole by a rounding the normal of the Surface points the other way.
- **The end.** A halving for the quality ends where the middle of a side is no other parameter than its ends. So the refinement ends. The most points a mesh may have (2¹⁸) stays as the guard against a quality that cannot be reached, and a mesh that stops there says so (`complete`). A lattice of more points than that is not laid: the refinement, which takes the coarsest triangles first, gives the evenest mesh that many points allow, and the distances of a lattice, which come out as small as a curvature is large, never decide how much memory is taken.

## 6 The rounds

A side on a Lane belongs to an Edge, and so to every Face at it. The Faces are refined in rounds:

1. Every Edge is sampled by its Curve. Every Face asks for the halvings by which the sides on its Lanes meet its quality; a Face whose Loops cross asks for its Lanes to be matched, then for half the chord. The Edges take them.
2. Every Face is triangulated with its lattice and refined as far as it can be without a new sample. It records every side on a Lane that a row of the table asks to halve, and goes on with its other triangles.
3. Every Edge takes the halvings asked for it, by whichever of its Faces. Every Face at an Edge that changed takes the new samples into its triangulation and goes on refining from where it stood.
4. Steps 2 and 3 repeat until no Face asks.

A round is a function of the state before it: the Faces of a round work side by side on separate threads, each on its own triangulation, and the halvings of an Edge are a set that does not depend on who asked first. So the result is a function of the Faces.

A new sample can lie beyond another side of the rim of a Face whose Loops lie closer than the chord. That Face then takes the next step of the table in [The samples of an Edge](#1-the-samples-of-an-edge), and its group is tessellated again from the samples of the Curves; the other groups stand.

**Groups.** A request joins the Faces at its Edge. Faces that no chain of Edges with requests joins never influence each other, so the tessellation of a group is a function of the Faces of the group alone, and the tessellation of a World is that of its groups.

**An update.** Every group with a Face that changed is tessellated anew, from the samples of the Curves. A group that comes to ask for a request of an Edge it shares with a Face outside takes in the group of that Face and starts over. Every other Face keeps its mesh. The result is the tessellation from scratch, in every bit. The tessellator before reached the Faces that changed and those at an Edge whose samples changed.

**Some Faces alone.** What a Face asks of an Edge is known only once the Face is tessellated, and no Edge joins two Bodies. So the mesh of one Face, or of some, among all Faces of the World is found by tessellating the Bodies of those Faces, once for all of them. The mesh of a Body does the same and joins the meshes as they come.

## 7 The mesh of a Face

What a Face delivers (`FaceMesh`): the points, the normal of the Face and the (u, v) at each, so that every triangle is a triangle in (u, v); the triangles, counterclockwise seen from outside; the normal at the middle of every side in (u, v), by which the view shades a large triangle on a curved Face without facets; per Lane its polyline on the points of the mesh, with the tangent and the curvature of the Curve and the position of each point among the samples of its Edge; per Vertex its point; the copies; and whether the refinement was complete. A Face narrower than the chord can have points and Lanes without a triangle ([The rim of a Face](#2-the-rim-of-a-face)). Every side on a Lane runs between two neighbouring samples of its Edge, which is what joins the meshes of the Faces of a Body into one closed mesh.

**Unrolling.** The triangulation has one vertex per point of the Face; the mesh has one (u, v) per point. Inside one sheet the two are the same. Where the Surface closes around a period, a point has its (u, v) on the first sheet a triangle takes it from, and a triangle that takes it from another sheet (one that reaches across the line where the period ends) takes a copy of it there: the same place of the Face, the same normal, another (u, v), one period apart along one direction or both. This is where the seam is, and the only place. It follows sides the triangulation has anyway and adds no triangle, no side and no place to the mesh. The copies are recorded, and by them the mesh of a Body and the STL export take the two as one point. A Lane that crosses the line passes both copies of its sample there, one after the other; the sample is one its Edge has anyway. The (u, v) of a copy lies beyond the end of the period by at most one triangle; in the tessellator before the points of a mesh ended exactly on the seam.

**Poles.** In (u, v) a pole is a side, and the points on it are copies of one place. The triangles along it that have no area in space stay: they make every (u, v) of the Face lie in a triangle, and the STL export leaves them out. Each point on a pole has the normal the Surface has there seen from its (u, v): on the pole of a sphere that is one normal, about the apex of a cone it turns, and the points lie as close as it turns ([The refinement](#5-the-refinement)).

**The normals of the sides** are those of the Face at the middle of each side in the (u, v) the mesh delivers, evaluated when the mesh is written: whoever reads the mesh gets the same numbers from the Face at those (u, v).

Stages 3 to 5 also mesh a rectangle of a Surface without a Face, for drawing a Surface in the trace: its four sides are sides of the mesh, so it needs no round.

## Costs

For a Face with b samples on its rim and n points in all:

- **Triangulation:** O(b·log b) for the rim: the sort of its points into the order of their insertion, and then a short walk and a few flips per point. A point of the lattice or of the refinement O(1) expected. A Face whose rim is two rows is O(n) without a search. A triangle is 66 bytes with the numbers of its sides.
- **Evaluations:** on a Surface with a distance in closed form one evaluation per point of the mesh and none for a decision. On the others one evaluation per point, one or two per side and one or two per triangle. The tessellator before took 18.6 evaluations of a Surface per point on average and one search by Newton.
- **Rounds:** a Face keeps its triangulation between rounds, so the work of a later round is that of its new points. The memory is that of the triangulations of the Faces tessellated together, and then of their meshes: all Faces of a World, or of a Body for its mesh. The tessellator before meshed the Faces of a Body 64 at a time and dropped each mesh once it was joined.
- **Periodic Faces:** six bytes per triangle for the sheets of its corners, on every Face, and one addition per coordinate in a predicate where a direction closes. The search for the line of the seam, which was quadratic in the samples for a Face that no line serves, and the cutting and joining of the chains are gone.
- **An update:** the groups of the Faces that changed. A plate whose plane shares halved Edges with every hole in it is one group.
- **One Face alone:** the tessellation of its Body.

## Where the code lives

- `kernel/crates/geometric-algorithms/src/triangulation.rs`: the triangulation.
- `kernel/crates/analysis/src/tessellate/`: `edges` (the samples of an Edge by its Curve), `beside` (the matching samples of Lanes that run beside each other), `rim`, `lay` (steps and chart), `lattice`, `handler` with one module per type and `handler/measured` for the measured foot, `refine`, `rounds` (rounds, groups, update), `unroll` (the mesh of a Face), `region` (the Face before any refinement: for the mass properties with samples of its own, and for the boundary mesh of a Face, the region it covers in its parameters, with the samples of the Edges shared among the Faces asked). The handler is chosen once per Face; the refinement is generic over it, so that its inner loop makes no dynamic call.
- The closed forms are the distances the analytic Surfaces of `kernel/crates/geometry` have anyway (`AnalyticSurface::signed_distance`).

## Tests and measures

- Every handler with a closed form is tested against the measured quality, the general case: over a sweep of triangles of its Surface, what the closed form accepts meets the measured quality with a tenth to spare, and what the measured quality accepts by a tenth the closed form accepts.
- Every lattice is tested against the refinement alone: the mesh with it meets the quality, with no more triangles.
- The rows without a search are tested against the search on a mantle, a whole sphere and a cap.
- The chart is tested against the Surface: away from a pole a distance in it is the distance in space times one factor in every direction, whatever the size of the Face (a plane twice as long as wide, a narrow patch of a cylinder, a patch of a sphere); about a pole the zone and its least length are those of the tangent cone.
- The points on the apex of a cone are tested against the turn of its normal, those on the pole of a sphere against their number; a box with a side of 3 × 1 against its halved edges, a cube against its twelve triangles.
- A Face on a periodic Surface has the same triangles in space wherever the period of the Surface begins (the parametrization turned about the period, the Face left in place). Its Edges have no sample but those of their Curves and the halvings.
- The triangulation of a periodic Face is tested against the triangulation of its sheets side by side in a plane: the middle sheet has the same triangles.
- The order of the insertions is tested for what it is for: two long rows of points opposite each other are triangulated with a number of writes that is a small multiple of the points; the curve passes every cell once and from each to a neighbour; the rounds double.
- The number of a side is tested through an insertion beside it, a flip that takes the side away and a split of the side.
- The plane that is not judged is tested against the same plane judged like any other Surface: the same mesh.
- The bench reports a digest of all meshes of a part, bit by bit, by which two builds are compared: a change meant only to save time must leave every digest as it was.
- A Face narrower than the chord is tested on a prism over a crescent between two arcs: no triangle where both arcs are one side, a finer chord where the Loop turns over, and a sample that comes later against the Face triangulated with it from the start.
- Holes that touch each other or a side of their Face in a point, and a Face that ends in a cusp, are meshed: their area is that of the Face within what the chord allows.
- An update gives the tessellation from scratch in every bit, over sequences of edits; the tessellation is the same with one thread and with many.
- The bench (`tess_bench`) reports per type of Surface the time, the evaluations, the triangles and their stretch, and measures the quality of every mesh at independent places.

## Open points

1. **No rule for the shape.** No point is put for the shape of a triangle ([Decisions](#decisions)): a plane has the needles its rim makes, as in the tessellator before. A reader that needs triangles of a bounded shape (a simulation, some exports) has to refine the mesh for itself; a refinement on top of the mesh of a Face, which leaves the samples of the Edges as they are, is not designed.
2. **The lattices of the measured types.** None has one. A lattice by the curvature at each place, instead of the largest of the Face, is not designed.
3. **The cost of an update** by groups is not measured on the parts of the performance tests. Since the rule of the shape is gone a Face asks an Edge for a halving only for the quality, so far fewer Edges carry requests and the groups are smaller than they were when this point was written. If a group grows too large there, the alternative is a finer bookkeeping of what a request depends on; it is not designed.
4. **The second evaluation of a measured foot** could be saved by the second derivatives at the first: the shape of the Surface there gives the height and the normal at the foot to the same order. Whether an evaluation of the second derivatives costs less than two of the first differs by type and is not measured.
5. **Rows without a search around two periods.** A whole torus is triangulated by search.
6. **Evaluations spent twice.** The points of the rim are evaluated when a Face asks for the halvings of its Lanes and again when it is triangulated.
7. **The memory of the mesh of a Body.** The rounds hold the Faces of a Body at once, because a Face is settled only when no Face of its group asks any more. Tessellating group by group as the groups settle, and joining and dropping their meshes, would bound it again; it is not designed.
8. **The normals at the poles of a torus whose tube reaches the axis and on NURBS Surfaces** differ along a side by up to 1.55 and 1.34 times the angle in the measure of the bench (before: 2.50 and 1.29). Where they come from is not found.
9. **The time of a triangle** is profiled, and lowered where the profile showed work without use ([Measurements](#measurements)). What is left is led by the evaluations of the types that are measured: six measures of a side and three and a half looks at a triangle per point of the mesh, each one or two evaluations, about a quarter of the whole time. That follows from measuring every side and every triangle the refinement passes through, half of which do not last. A lattice ([point 2](#open-points)) would put the points without passing through them; a bound for a triangle from the measures of its three sides would spare the look at its centre. Neither is designed.
10. **The grid of the chart.** On every type whose lengths depend on both coordinates the chart is fitted over 33 × 33 evaluations per Face: 7.6 % of the time and about a third of all evaluations of a Surface, for Faces of 50 to 500 triangles on average. The chart takes the size of its grid, and a grid of one piece per step was measured: 30.6 million evaluations of a Surface instead of 44.8 million. Two parts failed with it, so the lay still asks for the finest grid. What a coarser grid needs first: an axis without bends. The axis is piecewise linear and bends at each node by up to the ratio of the slopes there (1.25 at most); with the nodes far apart that bends a side of the rim that is straight in (u, v), and two Lanes closer than the bend cross in the chart though they do not on the Surface. An axis whose slope runs linearly between its nodes, inverted in closed form, has no bend; it is not built. The second of the two parts failed in the way from a triangle to a point, which started at a centre as computed; it starts at a corner now ([The triangulation](#4-the-triangulation)), and the grid has not been measured again since.
11. **The normals of the sides** cost one evaluation per side when the mesh is written, 5.4 % of the time on the types that are measured. The measure of a side evaluates the Surface at the same place. Keeping that normal with the side would save the evaluation where the triangle takes its corners from the sheets the measure saw, for 24 bytes per side, and the contract that the normals are those of the Face at the delivered (u, v) to the bit would hold only up to how the two are computed.
12. **The queue.** The triangles wait in a heap ordered by their longest side. On the types that are measured a triangle taken from it costs seven times what it costs on a plane, 4 % of the whole time: the evaluations between two looks push the heap out of the fast memory. Lists by classes of length would cost a constant per triangle. They change the order within a class, and with it the mesh.
13. **The lattice of a torus** leaves 37 % of the points of the tori to the refinement for the quality, most of them on the tori whose tube reaches the axis.
14. **Two triangles beyond the chord, and the angle on a Loft Surface.** Without the rule of the shape two triangles of one part deviate by 1.26 chords, and the normals along a side of another part differ by 1.25 times the angle ([Measurements](#measurements)); with the rule neither did. The cause is not found. The tessellator judges a triangle at the middles of its sides and at its centre; if a long triangle deviates more at another place, the measure of a triangle has to follow its length. That is to be checked before anything is built for it.
15. **A Body thinner than the chord as a whole,** whose walls share all their corners (a prism over a crescent of a few micrometres): the meshes of its walls coincide, a side belongs to four triangles, and the closed mesh of the Body is refused as a bug. A finer chord would part them; nothing asks for it yet.

## Decisions

Taken by the user:

- **No bound on the anisotropy.** A triangle may be as much longer along the straighter direction as the quality allows; cylinders and blends keep their strips from rim to rim. The first draft proposed a bound A as a third number of the quality (A = 4 was estimated at about 5.6 times the triangles of the tessellator before); it is dropped.
- **The Edges are sampled for the shape of the triangles beside them,** and the design of that comes before any code. Withdrawn with the rule of the shape, below.
- **No seam in the triangulation.** The seam is an artifact of the parameter plane and does not exist on the Surface: no side of the triangulation and no sample of an Edge is put for it, on any periodic Surface.
- **The whole design is signed off as one,** not step by step, and built in one piece.
- **No refinement for the shape.** The signed-off design refined every free triangle until it had no angle below 26.57°, the bound of Chew's second algorithm, and halved the sides of the rim for it. Measured, a plane took 4.7 times the triangles of the tessellator before, and small parts and parts of many planes took 1.3 and 1.2 times the instructions although a triangle cost less. The rule is taken out whole: the points for the shape, the halvings of the rim for it, the judging of a shape and the triangles it called forced. The decision before it, that the Edges are sampled for the shape of the triangles beside them, goes with it.

Rejected while designing, with the reason:

- **A point refused inside the circle over a side of the rim** (the rule of Ruppert's algorithm, which the tessellator before followed). With sides that cannot be split, the circles over the sides of a rectangle cover it and no point can be put at all; a cylinder of the tessellator before had 1.00 triangles per point of its rim.
- **The rim left as it is.** Measured: 5.9 % of the triangles of the planes stay stretched beyond 4, on 13.7 % of their area.
- **The Edges sampled for the shape from the rim alone,** before the interior is refined (a side of the rim halved while a corner of the rim lies low over it or a neighbouring side is less than half as long). Two rules and a constant instead of one rule; measured on five parts it took 37 % more triangles than halving on demand and still left triangles beyond the bound.
- **The seam as a line the rows of a lattice end on** (the second draft): every other row gets half a triangle on each side of the line. **The seam along the sides of a lattice,** in a zigzag: whole triangles, but the seam stays a chain of sides the triangulation must keep, the Faces without a lattice keep their line, and the Edges their samples. The periodic triangulation removes all of it, and the search for the line with its cases.
- **Shapes judged in the chart of the steps alone.** Next to a detail that is small along the straight direction of a cylinder (the side of a cross hole) that chart sees a needle where the Surface has a well shaped triangle, and the refinement would fill the place with slivers.

## Changed while building

Where the build departs from the text that was signed off. None of these was put to the user before it was built; each is open to review.

- **A chord on a Lane stands for the Lane in the chart** ([The samples of an Edge](#1-the-samples-of-an-edge)). The signed-off text had this as part of the measured quality of a side; with the quality judged at feet it is a rule of its own, for the sides on Lanes alone.
- **A side on a Lane is led past points of the mesh** that lie between it and its Lane, and they leave the mesh; the signed-off text held that no point lies there.
- **A step is no shorter than the chord,** and exact for a circle. The signed-off formula let a curvature at one place ask for sides far below the chord.
- **A lattice that does not fit the most points of a mesh is not laid,** and its rows are put from the outermost inward. The signed-off text put it point by point up to that many.
- **The quality is judged at feet.** The signed-off text judged a measured side by the Surface over the middle of its parameters against the chord, and a measured triangle by the Surface over its centre against its facet, with one evaluation each and nothing sought. That misses the normal that turns under a chord that cuts beside its Surface (the thin torus above, which the tessellator before caught by its search and a test of the kernel asks for), and it counts as a deviation what is only the parametrization carrying a middle sideways (a chord near a pole). The foot is what the tessellator before judged; it is now found in closed form or by one step. The cost: a second evaluation for a side whose first bound fails, and for most triangles of a measured Surface.
- **The closed forms** are the distance of a point from the Surface and its gradient, for every analytic type alike, instead of one formula per type in the parameters of the corners (a span about an axis, sagittas together). The sphere keeps the circle through the corners in addition.
- **The facet counts on every curved type,** also on a cylinder and an extrusion, where the signed-off text accepted every triangle whose sides meet the quality. A facet on a side that spans a step about the axis with its third corner a little way along the axis is tilted against the Surface; the tessellator before refined it.
- **The rim first** ([The refinement](#5-the-refinement)) is added to the order. It is the rule the signed-off text had for the sides on Lanes, applied to the sides of the mesh as well.
- **A quarter of a period** bounds a step and a side, in place of the rule that a chain around a period with fewer than four points asks for halvings until it has four.
- **The lattice is laid at 0.95 of its distances,** and on a sphere at 0.87, for the right-angled triangles between two rings. The signed-off text had the largest triangles and called those of a sphere equilateral.
- **Only the sphere and the torus have a lattice.** The signed-off text gave one to every curved type, to be kept where it beats the refinement alone. The blend had one and lost it by measurement; the sweep, the loft and the NURBS Surface never got one.
- **Chart and steps by one implementation** for every type, from the scales and the conformal chart the geometry gives, instead of a chart named per type.
- **The chart keeps the lengths of the Surface** but in the zone of a pole and across a Face narrower than the chord ([The handler of a Surface](#3-the-handler-of-a-surface)). The signed-off text, like the tessellator before, took every parameter line shorter across the Face than 2π steps as that long. That is the circle of one step about a pole only where the Face goes once around it; every other Face smaller than 2π steps in a direction was stretched to that length there, a rectangle of 92 × 47 to a square, and the shapes judged in the chart were not the shapes on the Surface. The zone of a pole is now ¾ of a step, not one step: with one step the first ring of a lattice lay deep inside it, where the chart is stretched around the pole, and the Delaunay criterion there joined the pole to the second ring. On the planes of the measured parts 14 % of the triangles were stretched beyond 4 for this reason and the refinement saw none of them.
- **A side along a pole is held to the angle** ([The refinement](#5-the-refinement)). The signed-off text exempted every side no longer than the chord from the angle, also the side along a pole, whose length is none by construction: the fan at the apex of a cone then took the apex at up to a quarter of a turn from its own direction, with the normal there.
- **The triangulation** carries six bytes of sheets on every triangle, not three or none, and rounds the coordinates around a period itself; it puts the sides of polygons in by flips; a Face that closes around two periods starts from its first point, not from its lattice.
- **Requests** are halvings and finer chords, and a sample that comes to lie beyond a side of the rim lets the group of its Face be tessellated again.
- **The mesh of a Body** tessellates all Faces of the Body together instead of in groups of 64, and the mesh of one Face tessellates its Body.
- **The normals of the sides** are evaluated when the mesh is written, not taken from the measure of the side: the contract that they are those of the Face at the delivered (u, v), to the bit, needs it.
- **Strips without a triangulation** became rows without a search: another way to build the same triangulation, so that everything after it is shared.
- **The points of a rim are inserted in rounds along a curve,** not in the order of the polygons ([The triangulation](#4-the-triangulation)). Among four points on one circle another diagonal may be chosen than in the order of the polygons, and the triangles have other numbers, which decide between equal triangles in the refinement: the meshes differ in places from those of the first build. Their number and their quality do not ([Measurements](#measurements)).

## Measurements

Chord 0.0625 mm, angle 0.2 rad.

**Before, all parts.** The kernel of main at `103164019`, the machine under load from other work, so times are noisy; counts are not (the time measured alone on the machine is in the table of the tessellator as built, below). `tess_bench` over the 927 of 1006 part tests that build, one thread, median of 5 runs per part: 71.3 s for 8.80 million triangles and 4.97 million points; 92.7 million evaluations of a Surface, 52.1 million of a Curve, 5.1 million Newton solves. A profile of every eighth part, the building of the parts included, is led by the bookkeeping of the triangulation (the general replacement 8.0 %), the refinement (7.3 %), the evaluation of NURBS (9.0 %) and of blends (8 %), and the queue (3.9 %).

| Surface | Faces | Triangles | Triangles per rim point | Stretch: median | 0.9 quantile | 0.99 quantile | Stretch above 4 | Above 16 | An angle below 20° |
|---|---|---|---|---|---|---|---|---|---|
| Plane | 6,519 | 226,236 | 0.85 | 10.46 | 71.3 | 915 | 86 % | 36 % | 86 % |
| Cylinder | 3,810 | 235,756 | 1.00 | 37.93 | 98.6 | 658 | 91 % | 66 % | 93 % |
| Cone | 361 | 26,979 | 0.98 | 7.77 | 29.8 | 389 | 70 % | 24 % | 82 % |
| Sphere | 353 | 616,203 | 25.99 | 1.66 | 2.16 | 3.10 | 0.2 % | 0.02 % | 0.2 % |
| Torus | 1,140 | 2,385,425 | 19.65 | 3.47 | 95.2 | 202 | 47 % | 34 % | 48 % |
| Extrusion | 53 | 7,005 | 2.08 | 3.60 | 119 | 4,239 | 47 % | 34 % | 48 % |
| Blend | 2,001 | 3,597,245 | 18.00 | 2.04 | 3.74 | 132 | 9 % | 3 % | 10 % |
| Sweep | 192 | 329,628 | 10.22 | 2.43 | 6.68 | 21.2 | 25 % | 2 % | 27 % |
| Loft | 496 | 648,405 | 16.19 | 2.79 | 442 | 1,394 | 42 % | 37 % | 42 % |
| GuidedLoft | 192 | 91,707 | 6.72 | 1.94 | 3.14 | 11.8 | 5 % | 0.6 % | 5 % |
| NURBS | 9,034 | 495,484 | 2.81 | 2.65 | 8.89 | 38.9 | 29 % | 4 % | 31 % |
| Offset | 690 | 141,696 | 4.39 | 2.10 | 4.49 | 61.4 | 13 % | 2 % | 13 % |
| all | 24,841 | 8,801,769 | | 2.28 | 67.0 | 452 | 27 % | 17 % | 28 % |

The stretch is measured in space, so the strips of cylinders, cones, tori and blends count as stretched in this table although they are what the design asks for. The table leaves out 2,060 triangles with a side at or below the linear resolution, 1,099 of them on spheres (the triangles on a pole).

**After, all parts.** The tessellator as built against the kernel of main at `103164019`, both measured alone on the machine one after the other: `tess_bench` over the same 927 parts, one thread, median of 3 runs per part. No part fails.

| | Before | After | After / before |
|---|---|---|---|
| Time, all parts | 25.56 s | 18.66 s | 0.73 |
| Triangles | 8,803,829 | 6,083,262 | 0.69 |
| Points | 4,972,578 | 3,742,874 | 0.75 |
| Points on the rims | 1,174,036 | 1,438,588 | 1.23 |
| Evaluations of a Surface | 92.7 million | 44.8 million | 0.48 |
| Evaluations of a Curve | 52.1 million | 22.9 million | 0.44 |
| Newton solves | 5.11 million | 32,592 | 0.006 |

| Surface | Triangles before | After | After / before | Per rim point | Stretch: median | 0.9 quantile | 0.99 quantile | Stretch above 4 | An angle below 20° | Normals of a side over the angle: before | After |
|---|---|---|---|---|---|---|---|---|---|---|---|
| Plane | 226,236 | 1,058,589 | 4.68 | 2.56 | 1.81 | 2.72 | 3.67 | 0.7 % | 0.7 % | | |
| Cylinder | 235,756 | 288,089 | 1.22 | 1.07 | 31.54 | 95.0 | 1,451 | 90 % | 91 % | 1.28 | 1.00 |
| Cone | 26,979 | 39,943 | 1.48 | 1.20 | 8.77 | 81.3 | 229 | 72 % | 79 % | 0.98 | 0.98 |
| Sphere | 616,203 | 557,019 | 0.90 | 20.40 | 1.51 | 1.95 | 2.86 | 0.04 % | 0.04 % | 1.00 | 1.00 |
| Torus | 2,385,425 | 2,146,207 | 0.90 | 15.59 | 2.31 | 83.1 | 171 | 41 % | 43 % | 2.50 | 1.82 |
| Extrusion | 7,005 | 4,100 | 0.59 | 1.08 | 22.18 | 87.1 | 8,440 | 92 % | 92 % | 1.14 | 0.98 |
| Blend | 3,597,245 | 1,010,200 | 0.28 | 4.60 | 4.32 | 46.9 | 160 | 52 % | 54 % | 1.29 | 1.00 |
| Sweep | 329,628 | 129,435 | 0.39 | 3.55 | 4.20 | 16.2 | 56.5 | 52 % | 57 % | 1.27 | 1.00 |
| Loft | 648,405 | 211,476 | 0.33 | 4.02 | 12.48 | 127 | 1,810 | 74 % | 74 % | 1.33 | 1.00 |
| GuidedLoft | 91,707 | 77,173 | 0.84 | 4.97 | 1.98 | 3.26 | 10.5 | 5.8 % | 6.2 % | 1.15 | 1.00 |
| NURBS | 495,484 | 439,853 | 0.89 | 2.32 | 2.95 | 7.85 | 26.9 | 35 % | 31 % | 1.29 | 1.34 |
| Offset | 141,696 | 116,522 | 0.82 | 3.13 | 2.57 | 11.2 | 418 | 30 % | 32 % | 1.28 | 1.00 |
| all | 8,801,769 | 6,078,606 | 0.69 | | 2.29 | 57.5 | 183 | 35 % | 36 % | | |

The measure of the bench is independent of the tessellator: the deviation at four places of every triangle, sought from the Surface, and the angle between the normals at the two ends of every side longer than the chord. No triangle deviates by more than the chord on any type (before: 1.03 chords on a NURBS Surface).

- **Planes.** Of 1,058,589 triangles 7,898 are stretched beyond 4. 1,518 of them are forced by the rim, 6,377 are narrower than the chord, and 3 are free and wider than the chord. Before, 190,811 free triangles were stretched beyond 4. The planes take 4.68 times the triangles, as the prototype said (4.6), and the rims 1.23 times the points.
- **Spheres.** The median triangle has a stretch of 1.51 (an equilateral one 1.15, half a square 2), 99 % stay below 2.86, and 99 of 557,019 are free, wider than the chord and beyond 4.
- **The stretch on the other curved types** is that of the strips along the straighter direction, which the design asks for. Blends, sweeps and lofts take a third of the triangles they took: they lie in strips along their guide now.
- **The normals of a side** stay within the angle on every type but two. A torus: 1.82 (before 2.50), on tori whose tube reaches the axis. A NURBS Surface: 1.34 (before 1.29). Both are open ([Open points](#open-points)).
- **Time.** The time follows the triangles: a triangle costs what it cost before, 2.3 to 3.4 µs on one thread by the size of the part. Parts with blends, sweeps and lofts are faster: the 34 parts that took more than 100 ms take 0.54 of their time, two of them 2.2 s and 1.8 s less, which is more than half of the whole gain. Small parts, which are mostly planes, are slower: the 423 parts that took less than 5 ms take 1.79 times their time for twice the triangles. 329 of the 919 parts with a time are faster, and the median part takes 1.11 times its time. The part that takes most more time is a plate with 900 holes: 611 ms instead of 280 ms, for 294,704 triangles instead of 118,940.

**The time of a triangle, profiled.** The tessellator as built above, one thread, all 927 parts, sampled by the clock of the processor; the building of the parts left out by its time. By stage, as shares of the time of the tessellation:

| Stage | Share | Of it |
|---|---|---|
| The refinement of a Face in a round | 50 % | the types that are measured 28 %, planes 8 %, tori 5 % |
| The triangulation of the rim | 12.4 % | the flips after the insertion of a point 9.9 % |
| The lattice and the rest of the first triangulation | 5.3 % | tori 3.1 % |
| The mesh of a Face written | 9.0 % | the normals of the sides of the types that are measured 5.4 % |
| The chart | 7.6 % | 33 × 33 evaluations per Face |
| The samples of the Edges by their Curves | 2.9 % | |
| The halvings of the Lanes before the first triangulation | 1.8 % | |
| The outline and the rim of a Face | 1.8 % | |
| The lay but for the chart | 1.9 % | |
| The rounds themselves | 1.7 % | |

By what the time is spent on: the refinement and the rounds 30 %, the triangulation 23 % and its exact predicates 3.5 %, the evaluation of Surfaces 23 %, memory (allocation and copying) 8 %, the chart 4 % besides its evaluations. Counted per point the refinement puts: ten triangles let wait, a third of them the same triangle written again by a flip of the same insertion; on the types that are measured 45 % of the triangles taken from the queue were gone by then, and a point cost 6.2 measures of a side and 3.5 looks at a triangle; a plane, which measures nothing, asked the table of the measured sides 27 times per point. The points of a rim took eleven flips each where three are usual.

**The time of a triangle, lowered.** What the profile showed as work without use is removed: the order in which a rim is triangulated, the triangles let wait twice or while a lattice is laid, the judging of a plane, and the table of the measured sides, whose place the number of a side in the triangulation takes ([The triangulation](#4-the-triangulation), [The refinement](#5-the-refinement)). One pass over the 927 parts, one thread:

| | Before | After | After / before |
|---|---|---|---|
| Instructions in user mode | 183.8 billion | 155.8 billion | 0.85 |
| Cycles, both run side by side under the load of other work | 147.4 billion | 131.1 billion | 0.89 |
| Triangles | 6,083,262 | 6,082,410 | 1.00 |
| Points | 3,742,874 | 3,741,963 | 1.00 |
| Evaluations of a Surface | 44.79 million | 44.79 million | 1.00 |

A triangle takes 25,600 instructions instead of 30,200. The time by the clock is not given: on the day of the measurement the same program took between 15 and 63 s for the same work, by what else ran on the machine. The instructions are the same on every run; the cycles were counted for both programs at once, each on a processor of its own.

The steps that only save time left every mesh as it was, in every bit: the digest of the meshes of each of the 927 parts is the same before and after them. The order in which a rim is triangulated changes which diagonal four points on one circle get and the numbers of the triangles; with it 852 triangles of 6.08 million went, the deviation stays within the chord on every type, and the normals of a side as before (a torus 1.70 instead of 1.82).

The new order of a rim brought two cases to light that the order of the polygons had not reached; each is mended at its rule. In a plane that closes, a flip that joins a new vertex to itself a period on left the side opposite its second corner unchecked ([The triangulation](#4-the-triangulation)). And the rule of the shape divided two numbers that both vanish, for a triangle between points of a rim that lie 10⁻¹⁴⁷ apart: there the condition has no constant part, and its interval is exact without the division.

A coarser grid for the chart was measured and is not built in ([Open points](#open-points)): 30.6 million evaluations of a Surface instead of 44.8 million, and two parts that failed.

**Without the rule of the shape.** The tessellator as it is now, after the rule was taken out ([Decisions](#decisions)) and the way to a point starts at a corner. The same 927 parts, one thread; no part fails. The instructions are those of one pass in user mode, the same on every run. The numbers are those of the build before main was merged in; after the merge 922 of the 927 parts have the same mesh bit for bit and five another, 4,584,079 triangles in all, from what main changed in how those parts are built (the tessellation of a Face is the same code).

| | Tessellator before (main) | First build | With the time lowered | Without the rule of the shape | Against main |
|---|---|---|---|---|---|
| Instructions, all parts | 269.8 billion | 183.8 billion | 155.8 billion | 121.5 billion | 0.45 |
| Instructions, the 431 parts that took less than 5 ms before | 6.65 billion | 10.29 billion | 8.65 billion | 4.78 billion | 0.72 |
| Instructions, the plate with 900 holes | 3.67 billion | 5.61 billion | 4.36 billion | 2.31 billion | 0.63 |
| Triangles | 8,803,829 | 6,083,262 | 6,082,410 | 4,584,129 | 0.52 |
| Points | 4,972,578 | 3,742,874 | 3,741,963 | 2,863,954 | 0.58 |
| Points on the rims | 1,174,036 | 1,438,588 | | 1,182,132 | 1.01 |
| Evaluations of a Surface | 92.7 million | 44.8 million | 44.8 million | 39.0 million | 0.42 |
| Evaluations of a Curve | 52.1 million | 22.9 million | 22.9 million | 19.4 million | 0.37 |

| Surface | Faces | Triangles | Per rim point | Stretch: median | 0.9 quantile | 0.99 quantile | Largest deviation over the chord | Normals of a side over the angle |
|---|---|---|---|---|---|---|---|---|
| Plane | 6,519 | 226,891 | 0.85 | 10.08 | 65.2 | 774 | | |
| Cylinder | 3,810 | 219,486 | 0.92 | 40.83 | 102 | 1,402 | 1.00 | 1.00 |
| Cone | 361 | 26,692 | 0.95 | 7.51 | 25.7 | 220 | 0.93 | 0.98 |
| Sphere | 353 | 534,051 | 22.31 | 1.50 | 1.93 | 3.15 | 1.00 | 1.00 |
| Torus | 1,140 | 1,946,707 | 15.82 | 2.17 | 81.8 | 171 | 1.00 | 1.55 |
| Extrusion | 53 | 3,096 | 0.91 | 25.41 | 112 | 13,477 | 0.96 | 0.98 |
| Blend | 2,001 | 848,314 | 4.21 | 5.35 | 54.7 | 213 | 1.00 | 1.00 |
| Sweep | 192 | 113,783 | 3.44 | 4.51 | 16.5 | 67.9 | 1.00 | 1.00 |
| Loft | 496 | 163,157 | 3.95 | 15.18 | 196 | 5,971 | 1.26 | 1.25 |
| GuidedLoft | 192 | 63,279 | 4.61 | 2.07 | 3.94 | 13.6 | 1.00 | 1.00 |
| NURBS | 9,034 | 359,883 | 2.03 | 3.80 | 10.3 | 62.2 | 1.00 | 1.34 |
| Offset | 690 | 78,790 | 2.43 | 3.06 | 34.3 | 4,841 | 1.00 | 1.00 |
| all | 24,841 | 4,584,129 | | 3.14 | 65.1 | 248 | | |

- **Planes** have the triangles of their rims again: 226,891, where the tessellator before had 226,236 and the rule of the shape 1,055,824. They are as stretched as before the rewrite (median 10.1, before 10.5).
- **Small parts and parts of many planes** take less than on main, where under the rule of the shape they took more.
- **Spheres** keep their rings: the median triangle has a stretch of 1.50, 99 % stay below 3.15. Next to a rim 3,071 of 534,051 triangles are stretched beyond 4, where the rule of the shape left 240.
- **Two triangles of a Loft Surface deviate by 1.26 chords** in the measure of the bench, in one part (a loft at the cut end of tubes, meshed in strips with a median stretch of 269). Neither the tessellator before nor the rule of the shape left a triangle beyond the chord. Where the two come from is not found. The tessellator judges a triangle at the middles of its sides and at its centre and the bench measures at other places, which a long triangle on a Surface that is not straight along it would explain; that is not checked. Open ([Open points](#open-points)).
- **The normals of a side** exceed the angle on three types: tori whose tube reaches the axis (1.55), NURBS Surfaces (1.34) and Loft Surfaces (1.25, in one part, the chamfer of the foot of a loft wall; 1.00 under the rule of the shape, 1.33 in the tessellator before). Where the last comes from is not found either.

**What the measurement found while building.** The first measurement of the built tessellator was 7 % slower than before, with 1.1 times the triangles, one part failing and the normals of sides 15 times over the angle on three types. The causes, each mended at its rule ([Changed while building](#changed-while-building)): the chart stretched every Face smaller than 2π steps to that size, so that the shapes it judged were not those of the Surface (planes: 14 % of the triangles stretched beyond 4, unseen); the lattice of a blend took 85 times the triangles of the refinement alone on a blend that passes a hole; a point for the shape placed by the true angles lay several turns around a tube from its triangle; and a point a rounding beyond a pole took the normal of S_u × S_v, which points the other way there.

**The direct bookkeeping** alone, before anything else changed. Every eighth part, 114 parts, 8.02 million triangles per pass, instructions in user mode of four passes: 99.6 billion before, 91.3 billion after, 8.3 % fewer. The meshes were the same.

**The rule on the plane, by a prototype,** before it was built. The mesh of a plane Face of the tessellator before was the triangulation of its rim alone, so the meshes of the bench gave the rims. A script outside the repository refined them by the table above and halved the sides of the rims in rounds over the plane Faces of each part; the other Faces only counted the samples they would take. 114 parts, 760 plane Faces, 26,250 triangles of the 761,188 of these parts.

| | Triangles | Against before | Stretch above 4 | Above 16 | Sides of the rims | Samples for the other Faces |
|---|---|---|---|---|---|---|
| before | 26,250 | 1 | 21,650 (82 %) | 10,600 | 27,172 | |
| the bound of 4, the rim left as it is | 82,142 | 3.1 | 4,809 (5.9 %) | 1,536 | 27,172 | 0 |
| the bound of 4, sides halved by the rule | 120,616 | 4.6 | 115 (0.1 %) | 12 | 42,042 | 2,222 |
| a bound of 8, sides halved by the rule | 53,177 | 2.0 | 6,437, of them 83 above 8 | 9 | 33,519 | 803 |
| a bound of 16, sides halved by the rule | 36,039 | 1.4 | 24,207, of them 25 above 16 | 25 | 30,341 | 449 |

Of the 115 triangles left beyond 4 at the bound of 4, 65 were forced by a corner of the rim and 2 had their point beyond a side of the rim that was not halved. The other 48 were left by the script itself, which decided without exact predicates. 539 triangles were narrower than the chord and were left; before there were 1,367. The most rounds of a part were 13. The order of the triangles that are not well shaped: the shortest side first took 120,616 triangles and left 115; the longest side first 129,259 and 376; the smallest angle first 135,182 and 650.

## Sources

- J. Ruppert, "A Delaunay refinement algorithm for quality 2-dimensional mesh generation", Journal of Algorithms 18 (1995).
- L. P. Chew, "Guaranteed-quality mesh generation for curved surfaces", Symposium on Computational Geometry (1993).
- J. R. Shewchuk, "Delaunay refinement algorithms for triangular mesh generation", Computational Geometry 22 (2002).
- A. Üngör, "Off-centers: a new type of Steiner points for computing size-optimal quality-guaranteed Delaunay triangulations", Computational Geometry 42 (2009).
- H. Borouchaki, P. L. George, F. Hecht, P. Laug, E. Saltel, "Delaunay mesh generation governed by metric specifications", Finite Elements in Analysis and Design 25 (1997).
- D. Engwirda, D. Ivers, "Off-centre Steiner points for Delaunay-refinement on curved surfaces", Computer-Aided Design 72 (2016).
- N. Amenta, S. Choi, G. Rote, "Incremental constructions con BRIO", Symposium on Computational Geometry (2003).

## Reusing meshes between views

Opening a Sketch or a SubD cage and previewing an edit need their own views of the part. Each view records the Faces the UI has received for that view. It can reuse a tessellation from the main view without transferring that record. For example, the first display of a Sketch after an extrusion sends every Face of its input even when the kernel can reuse every triangle.

For the requested quality, choose the first applicable row.

| Available level | Action |
|---|---|
| Same World version in the receiving view | Keep its meshes |
| Same World version in the main view | Share its meshes |
| Same World family in the receiving view | Update its tessellation for the changed Faces and their dependents |
| Same World family in the main view | Update from that tessellation |
| No matching level | Tessellate the entire World |

The extra lookup examines at most the two levels retained in the main view. Comparing versions costs one pointer comparison per arena. The lifetime of shared meshes follows the existing limits on retained levels. A view sends a Face when its own previous mesh or Body assignment differs, regardless of which view supplied the mesh.
