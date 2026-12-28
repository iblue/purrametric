# meowNURBS

**Status: the earlier implementation is ported as it was (decided by the user on 2026-11-28: port first, clean up afterwards).** Ported: the solver over a plane and over the rectangle of four corners, one chain or two over a plane (a ring trimmed by both), guides, the planar case, the operation and the feature. The band of a ring the plane does not hold (section 8) is built in the solver of the port, not ported from the earlier band. The thin plate, the other fairing of the earlier fill (section 9), is rebuilt on the solver of the port with that fill's rules and thresholds. Not ported: Delete Face › Delete and Fill. The principle and the open points below are not signed off; they are the target of the cleanup, which replaces the thresholds of the port by rules.

This document specifies the feature meowNURBS: a filled surface that closes a closed boundary of edges and curves with the fairest NURBS surface through it, meeting the faces beside its edges with the continuity asked for per edge (G0 to G3). The algorithm comes from an earlier code base of the same author (the fairing "meowNURBS" of its Filled Surface). This document takes over its principle and replaces what it decided case by case. The other surface features are specified in [surface-features.md](surface-features.md); the result is checked by the continuity measurement of the tab Evaluate (`pm-analysis`, module `continuity`). How the code is documented is described in [writing-docs.md](writing-docs.md).

## Goal

A command **meowNURBS** in the tab "Surfaces". Its input:

- **Boundary:** edges of bodies, curves of sketches and construction curves (each a piece per piece of its chain, [curve-features.md](curve-features.md), principle 6) that connect at their end points into one closed chain. Two ends meet where they lie within the sum of their tolerances (at most what a vertex holds), by the same rule as the boundary of a planar surface: edges of different sheets meet where their ends meet, without a vertex in common.
- **Continuity per piece of the boundary:** G0 (position), G1 (tangent), G2 (curvature), G3 (rate of curvature). G1 and up need the face beside the piece: a boundary edge of a sheet (one face) has it. An edge of a solid (two faces) or a sketch curve has none, and only G0 is offered there.
- **Guides** (optional): curves of sketches and edges inside the hole, with one **strength** from 0 to 1. The fill is drawn toward them, not through them. A construction curve is a guide as well, among them an Edit Curve shaped by its control points ([edit-curve.md](edit-curve.md); [curve-features.md](curve-features.md), principle 6).

- **Fairing:** meowNURBS (the default) or the thin plate of the earlier application's fill (section 9).

Its result is a new sheet body with one face on a NURBS surface. The edges of the fill keep the curves of the boundary, so Knit joins the fill with the sheets beside it into one sheet or a solid.

Typical uses: close the hole that Delete Face leaves in a sheet; cap the open end of a lofted or swept sheet tangent to it; build a free-form patch between surface edges with a smooth curvature flow.

## Principle

### Joining the selected boundary

Use the selected ranges and join their endpoints within the sum of endpoint tolerances capped at the maximum local tolerance. A Vertex or the endpoint of a split on one sheet can lie in the interior of a boundary Edge on another sheet. Only a chain already attached to one end of that Edge determines which side belongs to the fill.

| After including short boundary gaps | Action |
|---|---|
| All chains closed | Keep the selected ranges. |
| One open chain and no others, a loose Vertex and a unique short segment along an incident free Edge to the other terminal | Keep that segment with the lesser continuity of the two ends. |
| One open chain and no others, no unique short segment | Join the loose ends by a straight segment with G0 continuity. |
| Several open chains and a loose end projects inside the terminal Edge of another chain | Keep the interval from the attached end to the projection when both terminals have a unique match. |
| Both ends of the candidate Edge loose, or projection outside tolerance or at an endpoint | Keep the selected range. |
| A terminal participates in competing joins | Leave the chains open and report the gap. |

How a remaining gap between the two loose ends of the only open chain is closed follows from what a Vertex can hold:

| Distance of the two ends | What closes it | Said |
|---|---|---|
| within the sum of the tolerances of the ends (at least the linear resolution, at most the maximum local tolerance) | the ends meet: one Vertex | nothing |
| farther than that, at most the maximum local tolerance (1e-3 mm) | one Vertex whose tolerance spans the gap; the solver takes the step between the two ends away along the whole chain, as at every joint | warning |
| farther than the maximum local tolerance, along a short free rim between the ends | that rim | warning |
| farther than the maximum local tolerance, at most a thousandth of the selected length, no such rim, a planar boundary | a straight segment | warning |
| the same, a curved fill | nothing: the gap is refused before the solver | error `NotClosed.Apart` that names the gap, its length and the two pieces |
| farther than a thousandth of the selected length | a straight segment | warning |
| any of these gaps, and the fill cannot be built | | error that names the shortest gap, its length and the two pieces, and then the reason |

A segment shorter than the maximum local tolerance cannot stand in a curved fill: the Edges lie on the fill within tolerances of that size, so the Vertices at both ends of the segment would lie on each other. A planar fill follows the same rule, so that what closes a gap does not depend on whether its boundary happens to lie in a plane.

**Two pieces that cross right beside such a gap.** Whether a planar boundary meets itself is asked in one place for every contour in a plane: planar surfaces and fills, extrusions of open contours, and drafted ends. Two pieces that follow each other in the contour share their corner:

| The two ends at the corner | A crossing beside the corner |
|---|---|
| meet within the linear resolution | the contour crosses itself: it is refused, however close to the corner the crossing lies |
| lie apart, and from the crossing to the corner both pieces stay within that distance of each other and are shorter than the shortest Edge of that tolerance (ten times the distance) | belongs to the common end: the Vertex spans the distance and holds both pieces over the whole stretch; both Edges keep their full length |
| lie apart, and the pieces leave each other by more somewhere before the corner, or the stretch is as long as such an Edge or longer | the contour crosses itself: it is refused. A longer stretch encloses a region that Edges can represent |

The limit is the measured distance of the two ends, never the most a Vertex may have.

**Rule: no curved fill is laid over a straight segment that it would add itself and that is no longer than a thousandth of the selected length.** It is the same thousandth within which a gap may follow a free Edge: so short a gap is not seen when the boundary is selected, so it was not meant. The fill cannot make up for it. Along the segment it bends within 0.2 to 0.6 of the length of the step, whatever that length is, which is a crease. Before the rule, whether the fill was refused depended on whether the refinement happened to reach the tolerance (the table). A gap as long as the limit within the linear resolution is refused too. A short piece that was selected is a side of the fill and is not refused.

The outline of a wall between two pipes, whose last line ends beside its first arc by the step, solved without the rule. The radius is the smallest one of the fill at the samples along the segment.

| Step in mm | Fill | Radius beside the step in mm |
|---|---|---|
| 0.002, 0.010 | refused | |
| 0.005 | built | 0.002 |
| 0.020 | built | 0.012 |
| 0.030, 0.0373 | refused | |
| 0.05 | built | 0.024 |
| 0.1 | built | 0.024 |
| 0.2 | built | 0.041 |
| 0.5 | built | 0.13 |
| 1.0 | built | 0.30 |

**Whatever closes a gap by itself is said.** Every gap the fill closes between two selected pieces, along a free rim, as a straight segment or by a Vertex, is a warning of the feature with its length, the two pieces whose ends it joins and the place, however short it is: the step it makes shows in the fill. In the fill and in its solver an added piece is of a kind of its own (`MeowEdgeKind`), so that no rule takes it for a side that was selected. A planar surface adds nothing: its boundary closes or fails.

Compute the matches on the original ranges before trimming any of them, then join the ends again. Only the fill uses the reduced intervals, with the original Curve, PCurve and continuity. The source Body and references to its Edges stay unchanged. A remaining open chain can close by a segment only if it is now the sole chain. For m loose ends on n pieces the extra work is at most m² Curve projections, each followed by at most n pairs of corner tests. The match list takes O(m) space. A gap shorter than a thousandth of the selected length can follow part of a free Edge, subject to the same limit on arc length as for a path of whole Edges. Project the opposite terminal once per unused incident free Edge and require the foot to meet its corner alone. In the tolerance zone of the length limit the gap follows no Edge. A closed contour needs no projections.

### The steps between the curves

**Status: built, to be confirmed by the user.** Two curves that meet at a Vertex end within its tolerance of each other, not in one point: the pieces of a cut loft miss each other by 0.0001 to 0.0012 mm. A fill held to both has to climb that step within no length. No grid does, and as the refinement halves the intervals where the fill misses, it goes on halving there and the fill climbs more steeply each time, until it folds. **Rule: a fill is laid through the chain without its steps. At a step the curves on both sides move by half of it towards each other, and what they are moved by fades along the chain over an eighth of its length, however many pieces that is.**

- What moves the points is the least change of the chain that takes the steps away: it has no kink anywhere, not at the joints either (module `closed`).
- A step g bends a chain of the length L by 32 g / L² at most, however short the sides beside it are, and tilts it by about 4 g / L. On a chain 59.7 long with twelve sides from 0.017 to 18 and steps up to 0.0007 that is 2 · 10⁻⁵ in all, on one 319 long 3 · 10⁻⁷. It would show on a tiny chain only: a hundredth of the chain's own mean curvature is reached at a length of 500 steps, half a millimetre for a step of 0.001.
- It depends on the chain and not on how it is split. Moved within its own piece only, a short piece is tilted, and a fill carries a tilt of its boundary on over its whole width (the table).
- A miss is measured against the closed chain, the deviation of the fill, which becomes the tolerance of its Edges, against the curves themselves. It is about half the largest step or more where steps of one direction follow each other closely.
- A chain without steps is left as it is.

| A flat rectangle 100 × 60 with corners of radius 0.5, one side raised by 0.0005 | The fill in its middle |
|---|---|
| each piece moved within its own length | sinks by 0.108 |
| moved along the chain over 0.03, 1/16, 1/8, 1/4 or all of its length | stays within 0.0005 of the plane |

### The bends no smooth surface follows

**Status: built, to be confirmed by the user.** Where two pieces of the boundary meet, run straight on over the plane of the fill and bend across it, no surface with a tangent plane holds both: along one line of the plane it has one slope. The energy of section 1 has no least value there. The nearer the fill has to come to the bend, the more it costs, without limit, and the fill trades that against whatever costs it less, above all against a bulge of even curvature over its whole width, which has no third derivatives at all. How deep it goes, and to which side, depends on the grid: the fill of eight pieces of a cut loft, 88 wide with a rim 92.6 to 94.0 high that bends by 0.03 to 0.08 at its joints, reached down to 79.5 before the pull of section 1 was taken out and down to 16.2 after it. With half of the bends it rose to 170, without them it lies at 92.6 to 94.5. A larger share c of the plate does not cure it: with a hundred times c the fill with half of the bends still rises to 128, with a thousand times to 108.

Where the boundary turns over the plane by a small angle θ and bends across it by j, a smooth surface can hold both pieces, by a slope of j / (2 sin(θ/2)) across the rim. A whole rim of such joints makes a dome out of a wave: five arcs round a circle of radius 50, each risen by 0.5 in its middle, gave a fill 83 high at θ = 1° and 28 high at 3°.

**Rule: a fill over a plane is laid through the rim without the bends no smooth surface follows, and the energy counts from a surface of their own that holds them.** It is the rule for steps, one order higher (module `bends`).

- **How much of a bend** is taken out goes by the turn alone: 1 − k with k = min(1, 2 · 2 sin(θ/2))². The share k left to the fill asks for a slope across the rim of twice the bend at most, and of less the smaller the turn is, down to none. From 29° on the fill follows the whole bend, so the corners of a polygon with up to twelve even sides are as they were.
- **Along the rim** what is taken out of the height fades over an eighth of the length of the chain, by the place in arc length. The rim without a bend j curves by 4 j / L at most instead (L the length of the chain).
- **The surface of the bends** is a height field that takes that height along the rim with the least ∫∫ |∇²h|² + τ |∇h|², τ one over the square of a span of the first grid. The bending alone would again make a dome (9 high instead of 28 at θ = 3°), the slope alone leaves the splines to ripple beside the rim. What it misses of the bends stays missed: the fill does not go after it.
- **The grid is as fine across the rim as along it.** A bend fades over the same length both ways. Where the rim runs along an axis of the grid, only the spans along it are halved until the fill meets the bend (0.007 beside 0.22 in a fill 5 wide), and the bend then fades across from one wide span to the next, to the other side each time: a line of swings in the curvature that runs from the joint into the fill. So at a bend no span of one axis is more than twice as wide as one of the other, except where the bend moves the rim by less than the tolerance over the whole span. That is asked once the fill meets its rim and as far as the largest grid goes. Asked from the start it takes the knots a large fill needs to meet its rim: the eight pieces then missed it by 0.0018 instead of 0.0007.
- **Only joints between two pieces held in position.** A face beside a piece held to it says how steep the fill stands there. Over a rectangle or a band every side is a straight line of the domain, a slope across it bends no rim, and there is nothing to trade: a ring of the same arcs over its band stays between its rims.

| Five arcs risen by 0.5 round a circle of radius 50, θ at each joint | 0° | 0.5° | 1° | 3° | 10° | 20° | 28.9° | 29° | 40° | 70° |
|---|---|---|---|---|---|---|---|---|---|---|
| highest place of the fill | 0.50 | 0.50 | 0.50 | 0.96 | 1.49 | 2.28 | 2.92 | 2.91 | 2.10 | 1.17 |
| the same without the rule | 0.58 | 114 | 83 | 28 | 8.4 | 4.2 | 2.92 | 2.91 | 2.10 | 1.17 |

| The eight pieces, share of their bends | 0.1 | 0.25 | 0.5 | 1 |
|---|---|---|---|---|
| the fill lies at | 92.6 to 94.4 | 92.6 to 94.2 | 92.6 to 94.2 | 92.6 to 94.2 |
| the same without the rule | 90.4 to 98.6 | 91.5 to 150 | 92.1 to 170 | 16.2 to 93.8 |

The eight pieces reach the largest grid before they meet their rim everywhere, so their grid stays uneven at the joints: the curvature swings beside them in the four corners (open point 16). Over 98 % of the fill the mean curvature lies between −0.0017 and 0.0018 per mm (without the rule for bends and with the pull of section 1: −0.0012 to 0.058), right at the joints it reaches 0.16 (0.13).

The price is a second system of the same size on every grid, only for boundaries with such joints. The other pieces of a fill, and every fill without such a joint, are as they were.

### 1. One energy over one space

**Rule: the fill is the B-spline surface S = R + Δ that minimizes the energy of Δ, of what it adds to the surface R its sides span,**

E(Δ) = ∫∫_D (Δ_uuu² + 3 Δ_uuv² + 3 Δ_uvv² + Δ_vvv²) + (c / A) ∫∫_D (Δ_uu² + 2 Δ_uv² + Δ_vv²)

**over its domain D (area A), subject to the conditions of its boundary (section 2).** What R is, is below; where the sides span no surface, R = 0 and the energy is that of the fill itself. The first integral is the variation of curvature (the third derivatives), the second the thin plate (the second derivatives). The third derivatives alone leave a tight bend of constant curvature free of cost, so the fill would gather its turn in one bend at an edge held only in position; the share of the plate prevents that. c is dimensionless and the ratio c / A makes the energy independent of the size of the fill: the same shape at every scale. The weights 1, 3, 3, 1 and 1, 2, 1 make each integrand the norm of a tensor, independent of how the domain is rotated in its plane.

The unknowns are the control points of one tensor-product B-spline of degree p over a rectangle that contains D (all three coordinates, no height field). Outside D, inside the rectangle, the energy counts at a small share: the control points there stay determined, and they are the slack with which the fill meets its edges. The surface is trimmed by the boundary.

**Nothing but the energy and the boundary holds a control point** (*to be confirmed by the user*). The energy is 0 only for an even slope, and the positions along a closed chain determine that, so the system needs no further term to be definite. It had one: a small share (10⁻¹²) of the mean of its diagonal, which drew every control point towards the middle of the fill. The entries of the diagonal grow with the fifth power of how narrow an interval is, so between intervals of 0.07 and of 5.8 it was as strong as the energy of the whole surface: the middle of a fill of eight pieces, 88 wide, was drawn together to a fifth of its size along one axis, and a flat rectangle with corners of radius 0.5 was refused as folded. Over a plane the energy counts from the plane itself, which has none: the fill is the same, and the unknowns are only what it adds to the plane, so the parameters of the plane stay exact.

**What the energy counts from.** **Status: built, to be confirmed by the user.** An energy of the fill itself lets it forget its sides: a section that two rails carry along (a cylinder strip, a spline swept along two edges) is bent across, its energy is lowest where it is not, and a side held in position asks for nothing across. A strip whose ends are farther apart than about its width sinks to the straight chord between its rails in the middle: on the arc of radius 10 over a quarter turn, 40 long, by 2.35 mm. No weight c changes that, the plate alone does the same. **Rule: a shape the boundary asks for costs nothing; the energy counts what the fill adds to it.** The shape is the surface R the sides span:

- Between two opposite sides R runs straight from the one to the other. R takes the positions of the sides only: slopes, curvatures and their rates are conditions of the later orders, met by Δ.
- Over a rectangle the two ways, P across u and Q across v, are put together as P + Q − PQ, which holds all four sides: the bilinearly blended patch. The three terms are nets of the fill's own grid, so R is exact in it, whatever the knots.
- A slope has no place in R. A polynomial that takes the slope of a side carries it over the whole distance to the opposite one, with a lever of that distance; what the energy makes of it fades over about the width of the side. A strip 3 wide held at one short end by a face whose slope changes along that end by 10° bent with 0.29 /mm at 3 mm of length and with 4.8 /mm at 50 mm when R took the slope, with 0.25 to 0.30 /mm at every length when it does not.

So R depends on the boundary only: not on the side the chain starts with or the way it runs (P + Q − PQ is symmetric), and not on how a side is split into pieces (each side is laid on its line by its length, section 4). It is exact, the energy 0 and the fill R itself, wherever two opposite sides are the same curve moved along the two others, ruled between them or shrinking toward a point: every extrusion, translation sweep, cylinder, cone and ruled patch, and the round of constant radius between two parallel tubes. A section that also turns on its way (a torus patch) is carried with its turn, below.

**A section that turns with its rails.** The bilinear blend carries what a side departs from its chord through space without turning it, so it cuts across the inside of a turn: a torus patch of the radii 30 and 10 was met within 0.50 mm at a quarter turn and 1.67 mm at a half. **Rule: two opposite sides are sections, the two others their rails; the departure of the section from the chord between the rails turns with that chord and about it.**

1. The turn of the chord from place to place along the rails is the least one that takes its direction from the one to the other. What is left is a twist about the chord, spread evenly over the rails: the one by which the first section, carried to the other end, lies on the second one best. Of the twists that differ by whole turns it is the one nearest to the turn of the rails about the chord.
2. The departure at a place is the mean of the departures of both sections, each turned to that place and weighted by how near it is. Its size grows with the chord, against a chord that changes evenly between the ends.
3. What this adds to the blend counts by a weight between 0 and 1 (the table). 0 is the blend.
4. The same is done with sections and rails exchanged. Each way counts by the share of the other one in what both add: where one adds nothing the blend is already the surface, as for a ruled patch.

| The weight depends on | none | in full | Why there |
|---|---|---|---|
| the agreement of the two sections once turned: the length of the sum of their products over the mean of their squares | 0.25 | 0.75 | 1 for equal sections, 0.8 for one of half the size, 0.25 for one of an eighth; 0 where they have nothing in common and no twist is the best |
| the difference of the twist from the turn of the rails | half a turn | a quarter | at half a turn, turning on and turning back are equally far and the number of whole turns changes; the weight is 0 there |
| the cosine of half the turn of the chord between two places | 0.25 | 0.85 | at 0 the chord turns back and has no least turn |
| the shortest chord over the highest departure | 0.1 | 0.5 | a chord of no length has no direction; an arc of 300° is 1.9 times as high as its chord is long |
| the common speed of the rails across the chord over their mean speed; it counts for their turn only, not for the whole | 0 | 0.5 | at 0 the direction of the rails is lost for a moment and their turn changes by a whole one (a rail that goes from a cusp to a loop) |

Every part is 0 where what it judges by is lost, so the surface follows its sides without a jump. The steepest places found are an end that is turned about its chord while the rails turn by 200° (the surface moves by 5.9 times what the sides move) and a rail whose loop turns over (4.2 times). Both ratios settle under steps finer by up to 4⁵; at the loop, without the last part, the ratio grows with every finer step (843 times at the finest).

Two simpler rules were tried. The twist from the sections alone, without the rails, misses the number of whole turns and turns a ruled patch between two different curves off itself by 0.0023. The turn of the rails alone, where the sections show none, bends sections that have nothing in common: the largest curvature of a fill whose one side bulges in and the other out rose from 0.17 to 0.23, and in the worst case from 9.6 to 19.7.

A torus patch of the radii 30 and 10 and a patch of a sphere of radius 10, over a quarter and over a half turn, are met within 0.00001 mm when held in position, 0.0001 mm in G1 and 0.0006 mm in G2; what remains is what the conditions of the higher orders leave between their samples.

**Guides that leave the surface.** (*to be confirmed by the user*) A guide far from R says that the fill is another surface than the one its sides span. Counted from R all the same, the fill keeps the curvature of its sides up to the guide and turns back there: four sides that arch up and a guide that lies flat across the middle gave a section that bends by 0.006 one way and by 0.005 the other. **Rule: R counts by the share the guides ask for.** The solver has two fills before a guide draws them, F(0) with the energy of the fill itself and F(1) with that of its difference from R. The share is the place between the two that lies nearest to the guides, in least squares over their length, held between 0 and 1.

| The guide lies | Share of R at full strength |
|---|---|
| on the fill counted from R, or beyond it | 1 |
| between the two fills | in proportion |
| on the fill counted from nothing, or on its far side | 0 |
| where the two fills are nearer to each other than a tenth of their mean distance | towards 1: the guide does not tell them apart |

At a strength s below 1 the share is 1 − s (1 − share), so that a guide without strength changes nothing. The fill follows the guide and its strength without a jump: over heights from 5 to 35 in steps of 0.05 no step of the fill is larger than 0.98 of that of the guide. Sides 82 and 127.6 long that arch up by 14.3, R with its middle at 28.6, strength 1; the curvature along the long way through the middle:

| Middle of the guide | R in full | R by its share |
|---|---|---|
| 28.6, on R | −0.0070 to −0.0056 | the same |
| 18 | −0.0060 to 0.0022 | −0.0021 to −0.0014 |
| 14.3, a flat guide | −0.0059 to 0.0052 | −0.0017 to 0.0017 |
| 10 | −0.0057 to 0.0085 | −0.0015 to 0.0053 |

The largest curvature of the whole fill, at the ends of the guide, is 2 to 7 % higher with the share for the last three. The guides look for their nearest points on the fill at the share they ask for.

**What only one side does.** R carries whatever a side does along a line of the grid to the opposite side: the bump of a side that wanders, the line of curvature where a line runs into an arc, the crease where a rim of a band turns sharply. The curvature of the fill then has waves in its middle that no side asks for there, and the reflections show them. The energy of the fill itself lets them fade beside their side, but it also sinks a section that both sides share. **Rule: what a side does over lengths comparable to the width of the fill belongs to the surface; what it does over shorter ones belongs to the surface where the opposite side does the same, and otherwise to its side only.** There is no list of features (corner, jump, bump), and one length: the width of the fill at the place.

1. The *course* of a side is the curve between its ends whose second derivative is that of the side, smoothed three times by g − (a² g′)′ = f with g′ = 0 at the ends. The length a follows from the width w: a² = (∛2 − 1) (w / 2π)², so that half of a wave as long as the fill is wide is kept, nearly all of a longer one, and of a shorter one less with the sixth power of its length. Each pass weighs f with a kernel that is positive everywhere, so that the course never has more turning points of its second derivative than its side, nor larger or smaller values. A parabola is its own course.
2. The *detail*, the side less its course, stays in R as far as both opposite sides have the same: by the share the second derivatives of the two details have in common (the sum of their products over the root of the product of their squares; not at all at 0.89, in full at 1) times the agreement of their sizes, each against the length of its side (2 A B / (A² + B²), not at all at 0.25, in full at 0.75). Both are measured in a window as wide as the fill about each place, on the points of the boundary itself, in space or once turned as the sides turn along the two others, whichever agrees better.
3. R is spanned between the sides without the detail they do not share. The boundary itself is held as it is: the detail left out is a condition Δ meets, and it fades into the fill as it does without R.

So a section carried along rails, an extruded profile, the edges of a prism and a section that tapers are in R in full (the fill between a side and its copy, moved or scaled down to a tenth, is the ruled surface within 10⁻⁶ mm), and a joint, a corner or a wobble of one side is not.

**Where two details stop being the same.** Two equal jumps of the curvature that lie the share m of the width apart have 1 − 11.6 m in common. The first value, 0.89, is that of a hundredth of the width: carried across a fill, two jumps farther apart than that are two lines beside each other, nearer ones are one line that is a little softer than on its sides. The hundredth is a choice of what the eye takes for one line, not derived. The fill follows the boundary across it without a jump: where the joints of one of two equal sides drift until the details have 0.8 in common, the fill moves by at most 0.236 mm per step in five steps and by at most 0.041 mm in forty.

Between two sides of a line, an arc of radius 20 and a line, 40 long, the mean curvature half way changes within a hundredth of the way by this share of that of the arc:

| Joints apart, share of the width | 0 | 0.0025 | 0.005 | 0.0075 | 0.01 | 0.015 | 0.025 | 0.1 | the opposite side straight |
|---|---|---|---|---|---|---|---|---|---|
| 40 wide | 102 % | 99 % | 74 % | 28 % | 5 % | 2 % | 2 % | 2 % | 1 % |
| 12 wide | 102 % | 102 % | 99 % | 86 % | 56 % | 9 % | 8 % | 8 % | 4 % |

From a hundredth on, and against the straight side, the curvature along the fill has one turning point, that of the arc.

**The price.** Between two sides whose details differ the fill is only nearly ruled, the nearer the narrower it is, for the detail left out fades over about the width. A side that rises 8 over a length of 20, against another one; the largest distance from the ruled surface between them, in brackets with the energy of the fill itself:

| The opposite side | 5 wide | 10 wide | 20 wide | 40 wide | 80 wide |
|---|---|---|---|---|---|
| a wave, 8 up and 8 down | 0.01 (0.04) | 0.05 (0.24) | 0.22 (1.02) | 0.76 (2.33) | 1.47 (3.40) |
| straight | 0.00 (0.02) | 0.02 (0.12) | 0.13 (0.72) | 0.53 (2.06) | 0.92 (3.31) |
| the same, half as high | 0.00 (0.02) | 0.02 (0.15) | 0.14 (0.98) | 0.50 (2.87) | 0.64 (4.27) |

Three other ways to take the detail off were measured and dropped: levels of splines, each with spans half as long (the curvature turned back beside corners by up to 0.07); weights per function of the grid (up to 29 turning points on a line); a smoothing spline of the sixth order (it swings over, by 8 to 10 % in a strip). Half the width as the length comes about twice as near to the ruled surface and dips by 5 % beside the side of a narrow strip.

| Domain and sides | The energy counts from |
|---|---|
| four corners: a rectangle | the bilinear blend of the four sides and what carrying them with their turn adds, without the detail only one of two opposite sides has; held in position only, with no such detail and without guides the fill is that surface |
| a ring over its band (section 8) | ruled from rim to rim, without the detail only one rim has; round the ring nothing is spanned |
| three corners, five and more, a chain without corners, a ring over its plane | 0: the chain runs across the grid and no line of the grid is a side, so nothing is spanned between opposite sides. The energy counts from the plane, whose own is 0 |
| sides held in G1 or more | from the same surface: what they ask for beyond it is what the fill adds |
| guides | from the share of the same surface that the guides ask for (below); they draw the fill by their strength (section 6) |
| R folds or crowds | λR with the largest share λ at which the fill is regular (below) |

**Where the spanned surface folds.** Sides that bend far into the domain span a surface that folds although a fill of the boundary need not. A choice between R and 0 would make the fill jump with a small change of the boundary. The fill of a pass depends linearly on what its energy counts from: counted from λR it is F(λ) = (1 − λ) F(0) + λ F(1), and it meets the conditions of the pass for every λ, as both do. **Rule: the energy counts from λR with the largest λ in [0, 1] at which F(λ) is regular.** Regular is a fill whose regularity is at least a quarter: over neighbouring points of a grid finer than its spans the least of N · N′ / √(|N| |N′|), N = S_u × S_v, as a share of the mean |N| (1 on an even flat net, 0 where the parameters collapse or the normal turns by a quarter within a step, negative across a fold). Where even the best share reaches it only just, four fifths of the best are enough: there the boundary itself makes the parameters crowd (a corner of nearly no angle). λ is 1 for nearly every boundary, and follows the boundary continuously. It costs a second solve of the pass where λ < 1 and nothing where λ = 1. Where every share folds, the fill folds and is refused (section 5).

**Domain.** The parameters (u, v) of the fill are the coordinates of the plane over which the boundary is projected; the projected chain bounds D. A plane holds the chain only where its projection bounds an area: it crosses itself nowhere, and encloses more than the area a fill of this size cannot tell from none, its tolerance times its size (the diagonal of the chain). A chain that lies on itself over every plane (a line closed by the same line back: the closing line of a single open edge) bounds no domain and fails at once as `NoDomain`, before any grid is solved (*signed off by the user on 2026-12-08*). A boundary with exactly four corners (section 4) gets a rectangle as its domain instead: its four sides are the sides of the rectangle, each by length, and the surface is not trimmed.

**The wedge at a corner.** At a corner of the chain the fill's tangent plane is the plane of the two pieces' tangents, and the fill lies in one of the two wedges between them: the one under the chain's turn (convex) or the rest of the plane (reflex). The plane of the domain decides which: the fill takes the wedge the projected chain shows inside the domain. **Rule: of the two wedges the fill takes the one in which it stands farthest from folding over the faces beside, the one whose smallest dihedral angle with the faces beside the two pieces is the larger; a plane keeps of a corner at most the share of that angle that the wedge it shows keeps.** A face beside both pieces, whose tangent plane they span (the apex of a V of lines on a planar face), meets the fill at 0 in one wedge and at π in the other: a plane that shows the fill folded back over that face keeps nothing of the corner. Where no piece at the corner has a face beside (curves of a sketch), both wedges are open and the plane decides by the chain alone. This is the side of the face (section 2) at a vertex, where the plane of the domain and not the solver chooses the side.

#### Projected fills at reflex corners

The plane through the two tangents at an inward turn fixes the tangent plane of the fill. Even with G0 constraints only, an untensioned patch can continue that slope across much of the opening. The turn at the point of a V on a flat cap can push the fill beyond its guide. A short return can impose a twist over the rest of the sheet.

A reflex joint turns farther than the corner threshold in space and toward the outside of the projected polygon. The choice of fit uses the whole boundary.

| Domain and constraints | First fit |
|---|---|
| A rectangle, a band, multiple chains or no reflex joint | Spatial |
| One projected chain with a reflex joint and only G0 constraints | Height |
| A reflex joint with higher continuity and a kink in the projection | Spatial |
| One projected chain with a reflex joint, higher continuity and no kink | Height if the normal of every held support sample has a resolved component on the height axis, otherwise spatial |

For the height field let N be the nominal starting span count and h = √A / N. Use the same third derivatives, weight the squared second derivatives by c / h² and add (c / h⁴) ∫∫ |∇height|². At spatial frequency 1 / h the tension and bending costs agree. Bending has the same ratio to variation there as on the scale of the whole untensioned fill. Refining a boundary interval keeps h fixed. A uniform scaling thus preserves the shape. The two in-plane coordinates are affine, represented exactly at the Greville points. This keeps the tension from drawing the parameter grid inwards.

For a guide crossing width w, compare the two energies on one half wave of wave number k = π / w. Multiply the ordinary pull by (k⁴ + c k² / h² + c / h⁴) / (k⁴ + c k² / A). The guide retains its influence as the resistance to a broad deflection grows. Apply the same ratio to the boundary penalties at k = 1 / s, the inverse of the local span s. A boundary sample then has the same weight relative to bending on its own span before and after the energy change.

With fixed projected coordinates, a held tangent plane determines the slope both along and across the rim. Holding only the transverse slope leaves the patch free to tilt along a very short return, even if it stays close to the rim in position. For a direction d lifted into the projection plane, height axis N and support normal n, the slope is −(d · n) / (N · n). This gives the transverse velocity in the tangent plane. The second derivative of the patch in that direction is parallel to N, so dividing its required normal component by N · n gives the height derivative. Its tangential component also gives the acceleration for the third derivative.

All these targets are known before solving for the heights. One banded factorization on each grid holds all orders together, with another factorization for each update of guide positions. A held tangent plane adds one row per sample along the rim. The corrections for positions also correct fully held derivatives. A corner that releases a fraction b of a derivative blends the target into that same unknown, multiplying the residual by 1 − b and its squared weight by (1 − b)². These rows keep their reduced weight throughout the solve.

The height field fixes the projected coordinates of every point. If that constraint prevents the fit from reaching the boundary within the local tolerance or producing a regular Surface, release the projected coordinates and fit the three spatial coordinates with the ordinary energy. This gives a narrow folded rim room for parameter correction. Keep the same deviation and continuity checks for the spatial solution.

The solve uses the same banded system and one right-hand side in place of three. Finding the inward turn visits at most every joint and evaluates two tangents per joint. Lifting the net costs one pass over its control points. The resulting height field must still pass the Surface regularity and rim checks.

**Grid.** The fill is solved on a grid of spans, which is refined until the fill meets its conditions within their tolerances (section 5) or until the grid reaches its largest size.

### 2. The continuity is met order by order

**Rule: the conditions of the boundary are geometric, not parametric. They are met in passes, one per order k from 0 to the highest order asked for. Pass k holds the orders 0 to k. The target of order k is computed from the fill of pass k − 1: its derivative of order k across the edge, with the part that the continuity fixes set to the value of the face beside, and the rest kept.**

At samples along each piece, with d the direction across the edge in the domain, n the normal of the face beside and II its second fundamental form:

| Order | Condition | Target of the pass |
|---|---|---|
| G0 | S = C(t), the point of the edge | the point of the edge |
| G1 | S_d · n = 0 | S_d of the fill before, turned about the tangent of the edge into the tangent plane of the face, keeping its length |
| G2 | S_dd · n = II(S_d, S_d) | S_dd of the fill before, its normal part set to the normal curvature of the face along S_d |
| G3 | S_ddd · n = the third-order term of the face along S_d | S_ddd of the fill before, its normal part set to that term |

Each target is a full vector, not only its normal part: a condition on the normal part alone leaves the tangential part to the energy, which shrinks the derivative onto the direction of the edge (tangent on paper, folded in fact). The target is the exact linearization of the geometric condition about the fill before, so the passes converge on the geometric continuity and not on a parametrization of it.

**A turn of the curvature beside a held side.** The mean curvature along a line across a fill can rise beside a side before it falls (or the other way round). Such a turn that stays with a finer net belongs to the fairest surface through this boundary, not to the net. Measured on a sheet between two rounded profiles, 34 apart, held in G2 at two sides: the turn is 6.4, 6.3 and 6.5 % of the range of the line with nets once, twice and three times as fine. **For the user: G1 in place of G2 takes away the small turns that G2 asks for (on four of seven lines); one that stays with G1 and with G0 comes from the curves of the boundary, and only other curves change it** (on the middle line there it is 0.0017 with G2 and G1, 0.0014 with G0).

**Side of the face.** A G1 target lies in the tangent plane of the face, on one of the two sides of the edge. A fill that is joined to the face beside (the boundary edge of a sheet) has its side given by the orientation of the edge: the fill continues the sheet and does not fold back over it. The side is a fact of the construction, never a comparison of measured directions.

**Side of the derivatives.** The face beside often ends on a line across which a derivative of its surface jumps: on the end of its knots, beyond which a NURBS is continued with C2 only (every fill over the rectangle and every rebuilt Face ends so), or on a knot inside it. The curve of the edge in the parameter plane is that line only up to the tolerance of the edge and wanders to both sides of it. Read at the places of that curve, the third derivative is in turn that of the face and that of the continuation: a target of G3 that jumps to and fro along the edge, and a fill that rings with the period of the wandering. So all derivatives of the face are taken on the face's own side of the edge (`Surface::beside_curve`, by `MeowBeside::place`): where a line of a jump lies within the tolerance of the edge ahead, seen from the place across the edge into the face, the place is put onto the inner side of the line. For a joint of order k (the lowest derivative that may jump) only the readers of derivatives of the order k and up are concerned.

| The edge, against a line across which a derivative jumps | The derivatives taken |
|---|---|
| runs along it, on the end of the knots or inside them | those of the side the face lies on, at every place |
| crosses it | those at the place: the face lies on both sides, and its derivative jumps along the edge |
| lies farther from it than the tolerance of the edge | those at the place |

The same rule gives the derivatives of the thin plate, of the targets of Freeform ([freeform.md](freeform.md)), of Evaluate › Continuity and of every normal curvature asked at a Lane (`OrientedLaneRef::own_derivatives`).

The conditions are rows of a least-squares system with the energy. Their weights stay in the ratio the grid can follow: about a span squared per order. Higher weights make the rows of derivatives outrun what the splines can follow along an edge oblique to the grid. Within a pass, the rows of position are met by multipliers (augmented Lagrangian): the residuals of the positions are added to their targets until they are within the tolerance. The matrix of a pass does not change between its rounds, so one Cholesky decomposition of the banded system serves all of them.

A pass stops when the largest position residual is within 5% of the fitting tolerance or after ten corrections. Large residuals can persist at a turn that nearly disappears in projection or where a short piece returns alongside its neighbour. They influence which intervals are refined on every later grid. If a G0 fill still needs more than the maximum local tolerance after refinement, repeat from the first grid with up to twenty corrections per pass. Use the second fit only if it meets the model limit and passes the same fold and continuity checks. A successful fit keeps its original shape. With higher orders the positions also set the derivative targets, so they keep the standard budget. The retry costs at most one more refinement with the same grid work limit. Each additional correction costs three substitutions with the existing factors and one traversal of the sample rows. The final Edge tolerance limit still applies.

The face beside gives its derivatives analytically, up to the third order (`pm-geometry`); nothing is taken by differences.

### 3. Where the continuity cannot hold: one rule at every vertex

**Rule: at every vertex of the chain the data of the two pieces that meet there (their curves, the faces beside, the continuities asked for) are checked for compatibility order by order. The lowest order k at which no surface can meet both pieces up to the vertex is the order of the vertex. Every condition of order k and higher gives way at that vertex: over a relief along each piece, its target is blended into the fill before's own derivative, and its rows weigh little. Position never gives way.**

The compatibility conditions of order k are the conditions a surface of continuity k must satisfy at a point that lies on both pieces:

| Order | At a corner (the chain turns) | At a smooth joint (the chain runs on) |
|---|---|---|
| 1 | the tangent of each edge lies in the tangent plane of the other's face | the normals of the two faces agree |
| 2 | the normal curvature of each face along the other edge equals that edge's curvature along its normal | the curvature of the chain along the normal of the faces agrees on both sides, and the normal curvatures of the two faces across the chain agree |
| 3 | likewise for the rates of curvature | likewise for the rates |

Each is checked against the tolerance of its level, the same tolerances that Evaluate › Continuity uses (`ContinuityTolerances` in `pm-analysis`): what the fill promises at an edge is what the measurement then confirms. A result within the tolerance is compatible; there is no third case at this point, since the tolerance is the definition of the level.

This one rule covers what the earlier implementation handled with three mechanisms:

- **Corners whose faces do not agree** (the reliefs of the earlier implementation).
- **Joints**, where the chain runs on straight but its curvature jumps (a line into an arc: the rim of a sheet bent with a round). No surface of continuous curvature holds such a chain and is tangent to the faces beside it there: its normal curvature along the chain cannot jump. This is the incompatibility of order 2 at a smooth joint. The earlier implementation eased the positions about a joint (the fill left its edges by up to 0.007 mm there). Here position never gives way, see open point 1: the grid carries a knot line through each joint (multiplicity degree − 2, the highest a NURBS of the kernel takes with its curvature continuous), across the chain, and the fill bends about it within a fraction of a span. The line takes the place of the nearest even knot within one span. A boundary of many short Edges can have more joints than the grid has even knots there: the lines without such a knot come in addition, and a knot farther away stays, for its span has no line of its own.
- **Slivers**, pieces too short for samples of their own (the gaps a chain is closed over, the splinters cuts leave). A sliver shorter than the resolution of the grid carries no derivatives of its own: it holds its position, and the pieces either side meet each other across it, as if the vertex were one, see open point 4.

A piece whose own vertex is compatible, but which meets a piece that gives way there, gives way over a short relief too, so that both agree on the twist of the fill at the vertex.

### 4. Four corners: a rectangle

**Rule: a chain with exactly four corners is filled over a rectangle whose sides are the four sides of the chain; every other chain over a plane, trimmed by it.** A corner is a vertex where the chain is not tangent-continuous, by the rule of the tangent chains of the kernel: the angle between the tangents of the two pieces times the length of the shorter piece is above the tolerance of the vertex. Between corners the chain may have any number of smooth joints.

Over a rectangle every edge runs along a line of the grid: the boundary row of control points carries the position, the rows next to it the derivatives across, as exactly as the patch's own rows. The fill is not trimmed. Over a plane the edges run oblique to the grid and are met in least squares at samples, and the face is trimmed.

#### Which net a fill gets

| Asked for | The fill lies on |
|---|---|
| a chosen net | the chosen net, with exactly its degrees and spans, whatever net the fill below it has |
| no net, a rectangle without guides, and a light net passes | the light net |
| no net, anything else | the refined fill |

#### The light net in place of the refined fill

The refined grid is as fine as its hardest boundary asks for, and it starts at 16 spans. Many chains with four corners need far less: between two straight sides and two that are one curve moved, a net of two rows is the surface.

**Rule: over a rectangle without guides a fixed list of light nets is tried beside the refined fill, from few control points to many, and the first that passes everything below is taken. If none does, the refined fill stays as it is.** The refined fill is always computed; it is the measure.

- **The list.** Along each direction degree 1, 3 and 5 with one interval and degree 5 with two, four and eight: 2, 4, 6, 7, 9 and 13 control points, in the 31 pairs with at most 81 of them. Nine by nine is what holds the rate of the curvature at all four sides; no condition asks for more. The eight intervals follow a side whose curvature changes several times along it. A side whose curvature jumps, as from a line to an arc, has no curve of the list within the tolerance and keeps the refined fill. Every net is solved once with a fixed number of rounds, counted and not timed, so the result is the same on every machine. No net gets more knots than the list gives it.
- **The corners.** Beside a held side the curve of a crossing side has the derivatives of that side at the corner, up to the order held: it runs across the held side there, and no inner control point can turn it at the corner. A free fit of a side of 35 mm by eight intervals lies within 2·10⁻⁵ mm of it and still has a curvature of 2·10⁻⁴ /mm at an end that is straight, 30 times what G2 allows.
- **What it has to pass**, in this order:

| Reason to refuse | Measured by | Limit |
|---|---|---|
| Gap | the distance of the net's border from the four sides, square to them | the tolerance of the fill |
| Fold | the proof of regularity when the surface is built | proven regular |
| G1, G2, G3, up to what each Edge asks for | how two Surfaces part at a joint (`JointSide::mismatch`) | `JOINT_LIMITS` |
| Another surface | the distance from the refined fill between points at the same U and V: at every pair of its knots, at least 32 × 32 places | 0.002 of the width, the shorter mean length of two opposite sides |
| Unrest | ∫ \|∇h\|² dA, the change of the curvature over the area (h the second fundamental form) | 1.01 times that of the refined fill |

- **Three-valued.** A value within a thousandth of its limit does not pass, a distance within a twentieth.
- **No turn of the choice shows.** Where the outline changes slightly, or a guide gets its first bit of strength, the choice may turn from one net to the other. Since both lie within 0.002 of the width of each other whenever the light one is taken, no point of it moves by more than that, by construction. It is the same limit that a choice between two nets has everywhere. The places are dense enough: both nets meet the sides far closer than that, so they differ by the way they cross the fill, and where their difference swings five times across it, 32 steps miss the top of a swing by at most 3 %.
- **U and V stay too.** The net is fitted at the parameters of the refined fill, and the distance is taken at the same U and V. What is stored refers to them: the origin of a Surface Sketch is kept as (u, v) on its Face, and an entry of a Freeform names control points of a net that is laid along U and V. A net fitted freely, each point to its foot on the side, needs fewer control points (12 instead of about 26 on a real part), but its lines run elsewhere on the same Surface: on a real part by 1 % of the width.
- **A condition that is missed refuses the net.** It never bends the net further.
- **Two nets with as many control points** are looked at together and the calmer one is taken, since which of them comes first depends on where the chain starts. Where neither is calmer, neither is taken.

**The 1 % is a choice, not a derivation.** The exact surface between two straight sides and two alike is not the calmest one through them: a fine net leaves it by a fraction of a micrometre between its sides and gains a ten-thousandth. "Not above the refined fill" would therefore refuse the exact surface itself. A hundredth shows in no reflection, and a net with a small part of the control points is worth it. With half of it the parts below get the same nets, with twice as much two more of them.

Measured on the 260 fills of 105 parts, against the refined fill: 37 get a light net, seven different ones. The 1 % and the distance are far from being used up.

| Asked for along the sides | Control points before | Light net | Fills | Farthest from the refined fill | Change of the curvature |
|---|---|---|---|---|---|
| G2, G0, G2, G0 (a real part beside the 105) | 336 | 26 | 1 | 0.00035 mm | × 1.0001 |
| G0 | 336 | 36 | 9 | 0.0054 mm, 0.00015 of the width | × 1.0020 |
| G1 | 399 | 36 | 1 | 0.00009 mm | × 0.998 |
| G0 | 231 or 420 | 12 or 14 | 27 | 0.00006 mm | × 0.957 to 0.999 |

#### A chosen net

A fill of one chain can be asked for on a net of a chosen degree and number of spans. The fill is made as without it, on a light net or refined, and the net is the one of Freeform ([freeform.md](freeform.md)) on its Face, the pieces of the boundary its held sides with their continuity. What the net misses of G1 to G3 is reported per piece as a warning; what it misses of the position fails the feature. Cases and why it is no feature of its own: [class-a-surfacing.md](class-a-surfacing.md#patches).

### 5. What is accepted

**Rule: a fill is accepted when it meets its conditions within their tolerances, wherever no relief applies, and when it does not fold. Otherwise the feature fails with the piece where it misses.**

- **Position.** The Edges keep their spatial Curves. The fitted PCurves describe the feet of those Curves on the fill. The tolerance accounts for both the fit of each PCurve and the distance of the boundary from the Surface.
- **G1 to G3** outside the reliefs, measured as Evaluate › Continuity measures them.
- **Folds:** the regularity of section 1 is negative: the normal of the fill turns over between neighboring points of a grid finer than its spans (a fold turns it by half a turn within one step, a sound fill by a few degrees). A surface whose parameters collapse between those points is refused as a fold as well: as `ContinuityNotMet` where the boundary is held beyond position, else as `Folds`.

For a sampled distance the kernel reserves a margin of half that distance for variation between samples. If the estimate including this margin exceeds the local tolerance limit, the kernel checks the separation between every spatial Curve and its PCurve on the Surface over the full interval. It bounds the discrepancy on each smooth interval and subdivides inconclusive intervals. The largest verified bound supplies the tolerance shared by the boundary. An interval that cannot be verified within the limit gives `OffEdges` before the kernel creates any topology. Verification takes a pair of derivative evaluations per interval and a depth-first stack.

The grid is refined while it misses the tolerances and has not reached its largest size; the best grid is the one that misses least.

### 6. Guides

**Rule: a guide pulls the nearest points of the fill toward it in least squares, with a weight that is small against the energy and scaled so that the strength means the same at every size.** Samples along a guide pull their nearest points of the fill (found on the fill before, again before every pass). The weight per length of guide is a unit pull over the length of the guide over the fill and the fourth power of the width of the fill where it runs, times s / (1 − s) for the strength s. What the energy charges for a shape grows with the sixth power of how fine it is, what the guide pays for being met does not: the fill takes the long shape of a guide and lets go of its short wiggles. The unit pull is defined by the meaning of the strength: a guide along the middle of a square fill held flat at its edges, a tenth of its size above it, draws the fill half of the way up at s = 0.5. A guide to pass through exactly (an infinite weight) would crease the fill along it, so s stays below 1.

**The width is that of the widest place along the guide, twice its distance from the nearest edge, and not that of the widest of its samples.** With an even number of samples none lies in the middle of the fill. Read at the samples, the width of a guide with 20 of them came out a twentieth too small and its pull 23 % too strong: at a strength of 0.8 the fill jumped by up to 0.53 mm where the length of the guide changed the number of its samples from 21 to 20.

### 7. The grid is refined where the fill misses

**Status: signed off on 2026-12-02 and built.** It replaces the refinement of the port (every span shortened by the factor 1.5 per round, at most 72 spans along the longer side, twice that for a narrow domain). That limit counts spans, not cost: a strip 126 long and 1.4 wide starts at it and is never refined, although its system is a hundredth of the size of the largest square one.

**Rule: after a solve, every knot interval that misses by itself is halved, and the others stay. An interval misses where it holds a point at which the fill misses its tolerance, and by itself where that miss is more than what a worse one spreads there. This is repeated until no point misses, or until the next grid would cost more to solve than the largest grid allowed.**

- **Where a miss is.** The points at which the fill is measured (section 5): per piece the points of its edge with their feet on the fill. A miss is a point farther from the fill than the tolerance, or a sample whose normal is farther from the face's than G1 is accepted with, outside the reliefs (G2 and G3 are not measured by the fill yet).
- **Whose miss it is** (*to be confirmed by the user*). A fill that cannot follow its edge at one place swings about it on both sides, by less from interval to interval: to 0.43 of it in a quintic spline through given values over even intervals, to between 0.67 and 0.8 of it where measured beside a bend that the grid does not follow. So a short bend of a side made the fill miss along all of it, and every interval was halved for it. Now each interval has the worst miss it holds, as a multiple of the tolerance, and one waits whose miss is no more than 0.8 of a worse one per interval between them. The worst never waits, so every round halves one. With a share below what a miss spreads (0.6), the intervals beside the bend counted as missing by themselves and took the knots. The change from 0.6 to 0.8 was measured on curves fitted to displayed edges, not on the boundaries the kernel solves: four of them change by between 5 % more and 18 % fewer points, their energy by less than a tenth but for one, which falls by 28 %. It does not cure the boundary of open point 13, which that measurement had seemed to show.

| A strip 2 wide, straight but for a bend in the middle of one side | Every interval that misses: points along it, solves | Those that miss by themselves |
|---|---|---|
| 50 long, the bend 0.3 deep and 2 long | 113, 5 | 54, 9 |
| 50 long, 0.05 deep and 2 long | 87, 5 | 44, 7 |
| 50 long, 0.3 deep and 6 long | 71, 4 | 37, 5 |
| 200 long, 0.3 deep and 2 long | 91, 6 | 59, 9 |
| 200 long, 0.05 deep and 2 long | 61, 6 | 50, 8 |
| 200 long, 0.3 deep and 6 long | 89, 5 | 46, 7 |

- **Which axis.** A piece that advances mainly along u over the domain halves the u interval of the miss, otherwise the v interval. This is the choice the knot lines of the joints already make (section 3). An oblique edge that still misses is halved in the other axis once its direction there is the larger one; whether this is enough is open point 9.
- **Tensor product.** A halved interval runs across the whole domain. The refinement is local along an edge, not in the surface: on a strip this is nearly the same, on a square domain it costs a row or column of control points.
- **The first grid along a strip** (*to be confirmed by the user*). Over a rectangle or a band the sides are lines of the grid, and each way has its own number of spans: 16 along the longer side, and across as many as spans of the same length take, 6 at the least. The number along the strip does not grow with how narrow it is; where the sides ask for more, the refinement adds them. Before, the spans were square: 6 across a strip 1.6 wide made 144 along its 50. Over a plane the edges run oblique to the grid and the spans stay square.
- **Beside the short sides of a strip** (*to be confirmed by the user*). What happens at a short side fades over the width of the strip, which the spans along it do not know. So the first interval beside it is at most two widths long, and the rest is graded towards it. Beside a short side that is itself held to a face beyond position it is at most 2.5 times as long as the spans across.

How long the first interval may be goes with how long the side gives way beside a corner that contradicts it (section 4): a fill that has to give way within less than an interval swings there, which shows as ripples in the stripes. The length of the relief went with the root of the length of the strip, so that a long one gave way over several widths, and swung where its first intervals were short. Now the relief goes with the geometric mean of the side that gives way and of the width of the fill across it, at most four widths. So what happens at a short side is the same however long the strip is, and the same where a vertex divides the short side: with the piece met at the corner as the measure, a vertex half a unit before the corner of a strip 2 wide and 50 long nearly doubled its largest curvature along it at G2 (0.041 to 0.077).

| 80 strips, 50 and 200 long, 0.8 to 4 wide, between faces that their straight ends contradict, G1 and G2 | Square spans | Two widths, relief by the length | Two widths, relief by the width |
|---|---|---|---|
| swing of the curvature along it beside the ends, of its largest value: mean, worst | 0.082, 0.31 | 0.007, 0.17 | 0.006, 0.17 |
| swing across | 0.016, 0.11 | 0.022, 0.54 | 0.010, 0.07 |
| a side gives way over, in widths | 1.35, 4.3 | 1.55, 3.2 | 1.11, 1.7 |
| strips that swing by more than a tenth | 24 | 5 | 3 |

The three that are left are 3 and 4 wide and 50 long: there the even spans are shorter than a width already. At one width instead of two 27 of the 80 swing by more than a tenth.

| Strip 50 long, 2 to 1.15 wide, between two faces up to 13.8° to each other, G2 | Square spans | Its own spans each way |
|---|---|---|
| points | 149 × 10 | 21 × 11 |
| largest swing of the curvature along it | 0.0148 | 0.0009 |
| largest curvature | 0.617 | 0.617 |
| time | 100 ms | 14 ms |

A strip 50 long and 3 wide that is held at a short side to a face turning by 10° has a largest curvature of 0.189 with 253 points, 0.186 with the 1155 of square spans, and 0.338 without the short intervals there.

- **Neighbours** (*to be confirmed by the user*). An interval more than 2.5 times as long as the one beside it is halved too, on the first grid and after every round, until none is (`Place::graded`, the rule of the kernel's fits for how a refinement divides its spans; round a band the last interval lies beside the first). The control points then grow closer towards a narrow interval step by step and do not jump. The bound lies above the 2 that one halving makes, so that a refinement may narrow by one halving per interval, and below the 3 that a joint line makes halfway between two even knots, so that rounding decides neither. Only a longer interval is halved, never the narrowest one, so the finest spacing stays what the misses and the joints ask for. A narrow interval has two causes: a joint line near an end of the range or near another joint, where no even knot gives way, and an interval that is halved round after round beside one that meets its tolerance. Before the rule 6 of 130 directions of the fills of the part tests had an interval more than 4 times as long as its neighbour, one of them 32 times.
- **Beside a joint** (*to be confirmed by the user*). Where a line runs into an arc the second derivative of the boundary jumps by some J, while the curvature of the fill is continuous. So the fill has to stay off its edge there, by 0.0052 J h² between intervals of the length h (least squares; computed for a quintic spline with a threefold knot at the jump, 0.0051 measured in the solver; less at a higher degree). The first grid therefore has intervals beside each joint line of at most √(tol / (0.0052 J)), and grades the rest towards them. The miss fades by a factor of about three per interval away from the joint, so no other interval has to be narrow for it. With a tolerance of 0.0001 mm and an arc of radius 22 this is 0.6 mm: the narrow strips the refinement laid beside such a joint were four intervals wide, now they are two.
- **How a miss is shared along the lines of the grid** (*to be confirmed by the user*). Where a fill cannot follow its edge, neighbouring spans share the miss by the inverse of the weights of their positions. Over a rectangle or a band these weights fall with the square of the span, and the ratio of a sample's orders is that of its own span. Two things decide the power, by an estimate for two spans alone. A wide span w leaves (n / w)² of its miss to a narrow one n beside it, and since a miss m over a span n is a curvature of about m / n², the curvature it brings there does not depend on how narrow the span is. Beside a jump of the curvature the miss falls with the square of the span, so the narrow span leaves the same amount to the wide one however often it is halved. Over a plane the edges run oblique to the grid and a sample keeps the weight of its own span: heavier rows there outrun what the splines can follow.

| The weight of the position falls with this power of the span | Angle to the plane of two sides that agree at a corner, on the first grid and on the last one the refinement by the limits of a joint takes | Points along a strip of 200 and of 800, G1 and G2; at most 29 are wanted |
|---|---|---|
| 0, and the ratio of the orders by the shortest span of the grid too | 0.0081°, 1.1° | 25 and 25, 29 and 29 |
| 0 | 0.0081°, 0.39° | 25 and 25, 29 and 29, but the curvature beside the end of a strip of 50 leaves the range it has far from it |
| 2 | 0.0081°, 0.0003° | 25 and 25, 29 and 29 |
| 3 | 0.0081°, 0.0003° | 25 and 25, 29 and 43 |
| 5, as over a plane | 0.0080°, 0.051° (0.0001° two grids earlier) | 39 and 69, 135 and 261 |

  The estimate leaves out the rows of spans that a refinement makes, each narrower than the one before. Beside a cylinder whose rim is held with its curvature, with only the corner halved, the curvature there still grows with the power 2: from 0.0018 to 0.0097 per mm between the sixth and the ninth halving, against 0.39 and 45 with the power 0. Meeting the derivatives by multipliers, as the positions are met, made the angle there five times as large on the first grid and is not done.

| A line of `a`, an arc of radius `r`, a line, against a line, 45 apart | Halving where it misses: solves, points along the profile | With both rules |
|---|---|---|
| a = 2, r = 22 | 3, 35 | 1, 31 |
| a = 2, r = 88 | 2, 26 | 1, 27 |
| a = 6, r = 22 | 3, 39 | 1, 31 |
| a = 2, r = 5.5 | 4, 50 | 1, 35 |

- **Beside a side held to a rate of the curvature** (*to be confirmed by the user*). A G3 side gives the fill a rate of the curvature that it would not have by itself. The first interval across the side carries that rate on where nothing asks for it: in a quintic spline of least third derivative over even intervals the curvature then swings back by 0.063 of the rate times the width of the interval. So the interval beside a G3 side is at most as wide as keeps this swing below a hundredth of the curvature asked for there (of 0.001 per mm at the least, a radius of a metre), with the smaller of two as the rate: the one asked for, and its difference from the one the fill has when held to the curvature alone. It is no narrower than the length over which that rate moves the surface by the tolerance, (6 tol / rate)^(1/3): over a shorter one the sides do not tell what they ask for, and a side with a wild rate would refine for ever. An interval that is too wide counts as a miss, by how many times it is too wide. Where the refinement ends before every interval is narrow enough, a grid whose fill is accepted comes first, and only among those the one with the narrower intervals. Where the sides beside a G3 side run on with its rate the difference is none, and where it asks for no rate there is nothing to carry on: no interval is added in either case. With the difference alone, a side without a rate beside a corner where a line runs into an arc got two intervals more, for a rate that the fill has from the jump at the arc; they took no turn away (53 to 52 on 50 lines) and raised the squared change of the curvature by a twentieth.

  A hundredth is about the smallest step that a map of the curvature shows: over its colours from blue to red a hundredth of the range is a difference of 1.6 to 3.8 in the CIELAB space, and about 2.3 is just seen. The number is not critical, as the table shows for a fill of 45 × 25 mm with two sides held G3, one of them to another fill. It was solved outside the kernel, on a boundary read from it; counted are the turns above a hundredth of the range on 50 lines each way, in the mean and in the Gaussian curvature:

| The swing is at most this share | Turns in all | Control points | Squared change of the curvature, integrated |
|---|---|---|---|
| no rule | 377 | 25 × 19 | 0.0209 |
| 0.04 | 319 | 25 × 21 | 0.0179 |
| 0.02 | 313 | 25 × 22 | 0.0175 |
| 0.01 | 300 | 25 × 23 | 0.0173 |
| 0.005 | 300 | 25 × 23 | 0.0173 |

  The squared change of the curvature compares fills over the same boundary, but it does not judge a fill whose profile is itself unevenly curved: one that carries the profile from end to end has more of it than one that flattens the profile on the way.

  The rule is one of the third order. Beside a side held to its curvature at most, a fill that turns towards that curvature within less than an interval still swings; no interval is narrowed for it.

- **The largest grid.** A solve costs O(N b²) for N control points and half bandwidth b (section Costs). The largest grid allowed is any whose N b² is at most that of the square grid of 72 spans at the same degree. For a square domain this is the limit of today; a narrow domain may take far more spans along its length. The memory N b of such a grid is then at most that of the square one as well.
- **Span lengths are local.** Whatever is measured in spans uses the length of the knot interval at the place it concerns, not one length of the grid: the samples per length of a piece (a stretch between two samples is halved as often as the intervals it lies in), the weights of the rows, slivers, the reach of kinks and reliefs (the samples along guides keep the spacing of the first grid: refinement follows the edges, not the guides). On a grid of even spans this is the same number as before.
- **The grids kept.** As before, the grid that misses least is built and then accepted or refused by section 5.

| Case | What happens |
|---|---|
| the first grid meets the tolerance | no refinement; the result is that of today |
| a joint of the chain | the intervals beside its line are as narrow as its jump asks for from the first grid on |
| two curves that end within the tolerance of their Vertex, not in one point | the fill passes between their ends; the step is no miss, and nothing is halved for it |
| a strip | 16 spans along it however narrow it is, 6 across; the first interval beside a short side at most two widths long |
| misses along some pieces | the intervals of those places that miss by themselves are halved |
| a short feature in the middle of a long side | the intervals at it are halved, those beside it wait until it is met |
| misses everywhere | all intervals along the edges are halved, the uniform refinement as a special case |
| an interval ends up more than 2.5 times as long as its neighbour, by a halving or by a joint line | it is halved as well, and so on away from the narrow one |
| a miss in an interval already shorter than the distance between two measured points | the samples follow the interval (local span lengths), so the case does not arise |
| the next grid would exceed the cost | the best grid so far goes to section 5 |
| the system of a refined grid is singular | the refinement ends; the best grid so far goes to section 5 |
| a round does not reduce the largest miss | it counts like any other; only the cost ends the loop |

Fills that today need more than one grid get other grids, so their surfaces change within the tolerance, and some that fail today may build.

**The surface's part of the grid.** The grid's rectangle over a plane reaches past the domain by a share of its extent and the tolerance (`Policy::pad`, 0.02, the earlier fill's value), so that the control points that shape the rim are not the clamped ends; over a rectangle or a band it is the domain. A dome's rectangle reaches further (`Policy::dome_pad`, 0.15), room for a fill that runs on past its rim. Every fill's surface spans the rectangle of its kind of domain, the box of the domain's outline widened by `Policy::pad` and the tolerance, within its grid (`NurbsSurface::new_over`), and is checked for regularity there only: a dome's surface is cut back to it, and the dome may fold in the room beyond without being refused for it (the end cap of a sweep in the earlier corpus). The surface of every other fill is its grid, as before: a Surface Sketch may draw past the face on it (*decided on 2026-12-15 on the user's instruction to decide alone; the first rule, the outline's box widened by half its longest side, cut the surface a Surface Sketch of a part test drew on*).

### 8. A ring: over its plane or over its band

**Status: built without the user's sign-off (the translation of the earlier files needs it), to be confirmed.**

**Rule: two closed chains (a ring, the fill between them) are filled over the plane of section 1 where that plane holds the ring, and over their band otherwise.** The plane holds the ring where the chains project onto it as two loops, one inside the other, neither crossing itself or the other (section 1); where the ring lies on the plane more than it stands on it (of each point of either chain and the other chain's point nearest to it over the plane, the rise along the plane's normal is at most twice their distance over the plane); and, where the ring is held beyond position, where the largest grid over the plane gives the ring's narrowest width as many spans as one function of the fill covers (its degree and one; on a narrower ring what the two rims ask for meets in the same control points and ripples the fill). Over the plane the fill is trimmed by both chains. The two thresholds are the earlier implementation's.

**The band.** The domain is the cylinder [0, L) × [0, W], closed round u: L is the mean of the chains' lengths and W the mean distance of their points at the same u (below). Chain a lies on the line v = 0 and runs along +u, chain b on v = W and runs along −u: both have the fill on their left about its outward side S_u × S_v. The surface is periodic in u and clamped in v, and it is not trimmed: its two boundary lines are the chains, met by rows at samples as over a plane, and the energy of section 1 is taken over the cylinder, with A = L · W, of what the band adds to the surface ruled from rim to rim. Chains that lie on each other (L or W not above the linear resolution) bound no band and fail as `NoDomain`.

**Where the chains lie on their lines.** Each chain lies on its line by length: each piece over its share of the chain's length, its points by their length along it. Vertices of the two chains that are each other's nearest points on the other chain (a rim and its offset: the ends of their pieces), in the same order round the ring, are anchors: chain b is laid so that its anchors lie at the u of their partners on chain a, by length between them, and the band joins them by straight lines of its grid. Without anchors chain b is turned round its line to where the band twists least: where the sum of the squared distances of the two chains' points at the same u is least.

**The grid.** Even spans round and across, the knot lines of the joints of section 3, refined by section 7. The period starts in the middle of the widest gap between the knot lines of the joints. The vertices of a chain that are not joints (its corners) lie on straight lines over the band, so over the band every corner is a kink of section 3. **The ordinary refinement floor round the ring is the band width divided by 400.** Over the plane a chain's shape lies in its curve over the plane; over the band each chain is a line of the grid, and the surface itself has to turn as the chain does, so a tight round of a chain asks for short spans round the ring wherever its curvature jumps (from a line into the round). The energy is of the parameters: a few spans far shorter than the band's width outweigh the rest of the band, which runs off along the round's line. Measured between a circle and, 60 away, a square with rounds of 3, 10 and 20: refined without the floor the band held 17 %, 45 % and 0.2 % less volume than the earlier band, with the floor 1.7 %, 0.3 % and 0.2 % (the earlier band's value of the floor, there the floor of its spans round the ring). A true corner has a jump in tangent along the straight rim of the parameter domain. At a missed interval containing such a kink, or one within its own length of the kink, a single additional bisection is allowed down to the width divided by 800. The interval and its neighbours on both sides of the turn need freedom to follow the incoming and outgoing tangents. Proximity is measured modulo the period. A smooth round with a jump in curvature keeps the ordinary floor. Testing the extra level costs one scan of the kinks for a candidate interval and the grid work limit is unchanged. Where the permitted spans do not meet a chain within the tolerance, the fill is off its edges by what remains (section 7): the edges take it up to the bound of the model, and beyond it the fill fails (`OffEdges`). The earlier band met its rims exactly with these spans: it fitted each rim's row as a spline of its own with the rim's vertices as breaks, and solved only the rows between; a corner of a rim (a square's) and many tight joints (a scalloped rim) are met only so, and fail here. The unknowns run across first, and round the ring in the order 0, N − 1, 1, N − 2, … of the N functions round it: the functions on either side of the period's start then lie side by side, and the system stays banded (section Costs).

| Ring | Domain |
|---|---|
| both chains project as nested loops, the ring lies on the plane, wide enough | the plane, trimmed by both chains |
| the chains cross over every plane, or one does not lie inside the other | the band |
| the ring stands on its plane (the walls of a tube between two outlines) | the band |
| the ring is held beyond position and is narrower than p + 1 spans of the largest grid | the band |
| the chains lie on each other | `NoDomain` |

### 9. The fairing: meowNURBS or the thin plate

**Status: built; signed off on the user's instruction to decide alone (2026-12-15).**

**Rule: a fill is faired by meowNURBS (sections 1 to 8, the default of a new fill) or by the thin plate, the default fairing of the earlier application's fill, which builds the surface that application built: of one chain the fill of least bending through it, its derivatives across set as there (9.2); of a ring the band of profiles from rim to rim (9.1).** The thin plate takes no guides: a fill by the thin plate with guides fails (`Parameter.GuidesWithThinPlate`). Both fairings share the steps of the operation (the pieces, the slivers, the chains, the closing line of one open chain, the direction, the plane of a planar chain whose faces beside the plane keeps the continuity of) and the sheet they build, and both build one face.

| Fill | meowNURBS | thin plate |
|---|---|---|
| one planar chain the plane keeps the continuity of | the plane | the plane |
| one chain | sections 1 to 7 | the height field, the dome or the full plate (9.2) |
| two chains (a ring) | over the plane or the band (section 8) | the band of profiles (9.1) |
| guides | drawn toward them (section 6) | fails |

The earlier application's other fairings, the minimum curvature and the minimum variation with its tension, differ from the thin plate in the energy of the height field only (rings, domes and the full plate are the thin plate's in that application); they are not built, and the translation keeps translating them as meowNURBS, as before (not decided, see the plan).

#### 9.1 The band of profiles

**Rule: per place round the ring the band is the profile from chain a's point there to chain b's, the Hermite curve that leaves each rim as the continuity asked for there says.** The vertices of the two chains correspond as over the band of section 8 (each chain by length, by the anchors, else by the turn of least twist); between two vertices a piece's parameter is linear in the place, as in the earlier band, so that the rims' points, and with them the profiles, are as smooth round the ring as the pieces are. (Linear between the entries of the band's table of lengths, the rows had a kink at every entry, and the fit round the ring did not converge on rims of uneven speed.) The profile is a Bézier curve across the band: of degree 1 where every piece is held in position only (the band is ruled), 3 where some piece is held in tangency, 5 where some piece is held in curvature; a piece held in G3 is met in G2, as the earlier band met it.

| At a place of a rim | The profile there leaves the rim |
|---|---|
| the piece is held in position only, or has no face beside | along the chord to the other rim's point, at its length |
| the piece is held in tangency | in the face's tangent plane, across the rim away from the face, turned along the rim toward the other rim's point by at most 45°; at the speed of the chord's share along that direction, at least a quarter of the chord |
| the piece is held in curvature | as held in tangency, its second derivative the face's normal curvature along that direction (its tangential part zero) |

| At a vertex of a rim | The profiles beside it |
|---|---|
| the same edge on both sides (a closed edge's own ends) | nothing changes |
| a joint: the rim runs on (the kernel's rule of tangent chains) and the two pieces do not agree to the second order over the longer one's chord within the tolerance of the vertex (the kernel's rule of continuity) | stand square across the rim at the joint and turn along it from the middle of each piece on (a quintic smoothstep over its first half) |
| a held piece meets a held one | both come to the mean of their derivatives at the vertex, over 0.3 of each piece |
| a piece held in position only meets a held one | it takes the held one's derivative at the vertex, over half of its piece |
| two pieces held in position only | nothing: both leave along their chords, which meet |

So the derivatives across are continuous round each rim, and the band is one surface. The control points of the profiles at every place round the ring are fitted by one periodic cubic spline of the kernel's fit (`Nurbs::fit_closed`), to its accuracy at the rims and to a millionth of the band's width at the inner rows (tangent and curvature data of the faces beside); the band is the NURBS surface of those rows, closed round the ring over its length and of the profile's degree across its width. The kernel's surfaces are C2 within a face, so where a row turns at a vertex (a corner of a rim whose faces differ) the fit refines there instead of breaking, as the earlier band broke its rows into C0 pieces; a corner of a rim that the fit cannot follow within its spans fails as `Surface`. The constants are the earlier band's (45°, a quarter of the chord, 0.3 and half of a piece, a millionth of the width).

| Ring | Result |
|---|---|
| both rims held in position only (two chains with sliver gaps, a frustum) | ruled |
| rims tangent to their caps (a round's band between two planes) | cubic or quintic profiles bulging out of the caps' planes by the speed of a quarter of the chord |
| a rim held in tangency, the other in position | cubic, leaving the held rim along its face, arriving along the chord |
| the chains lie on each other | `NoDomain` |
| the profiles cross or stand still | `ContinuityNotMet` (held beyond position), `Folds` (position only) |

#### 9.2 The thin plate of one chain

**Rule: the fill of one chain by the thin plate minimizes the plate's energy (the second derivatives) over its plane, its derivatives across the held edges set by the earlier application's case of the chain and the faces beside.** The chain is projected onto its plane as for meowNURBS (a chain of four corners whose plane keeps less than half of it onto the rectangle of its sides); the degree is 3, 5 where some piece is held in curvature. Near a corner whose faces differ the fill is held in position only, near any vertex at most in tangency (within a span).

| The chain and the faces beside | The fill |
|---|---|
| over its plane, without a kink, every face beside a held piece leaning on the plane (its normal within 78.5° of the plane's, a cosine of 0.2) | a height field over the plane: S = O + u e1 + v e2 + h N, the heights of least plate energy; G1 the height's slope across from the face's tangent plane, G2 and G3 from its curvature, met in least squares by their tolerances, the weight of the rows growing tenfold while they gain |
| without a kink, every held piece's wall standing round the gap (leaving the edge within 0.7 rad of the plane's normal, toward the fill's side) | a dome: all three coordinates free, the derivative across each held edge prescribed as twice the wall's direction, the energy of the order of the continuity plus one (the plate for G1), its rows met exactly; the parameters fold at the rim, a dome that folds them inside is refused |
| otherwise (a kink, walls leaning away, a rectangle) | the full plate: all three coordinates free, its rows met exactly by their multipliers (the derivatives across along the faces' normals), each sample moved to its point's foot on the fill |

Every solver's energy is integrated inside the chain's outline at 16 points per span of the first grid along each piece (two per side of the dome's sub-cells, at least 32 per piece), the outline of the earlier dome. A coarser polygon leaves the crescent between it and the rim, where the rim's rows sit, all but free of the energy: with 32 points per piece the cap of a sphere sank 0.6 % below the plate's paraboloid. The grid is refined as meowNURBS refines its own (section 7): from 16 spans, every knot interval where the fill misses its edges (a height field or a dome also tangency within 10⁻³ rad) is halved, with samples as fine as the intervals there, until it misses nowhere or the next grid would take more work than the largest square one of 72 spans. (The earlier fill's even refinement by 1.5 with a gain of a quarter missed the tolerance of some fills whose miss lay at one place.) The fill's surface is the grid's part over its outline (section 7). The best grid's fill is refused (`ContinuityNotMet`) where it lies farther than 10⁻³ of its size from its edges, misses tangency by more than 0.05 rad or runs far off its edges' box. The thresholds are the earlier application's, held by the policy of the port (section "What the earlier implementation decided case by case"), to be replaced by rules with those of meowNURBS.

| Case | Result |
|---|---|
| the tangent cap of a tube (a circle, walls below it) | the dome: over a disc of radius R the plate's polynomial h = (R² − r²) / R, its top R above the rim |
| the tangent cap of a sphere's cap (the faces lean on the plane) | the height field: the plate's paraboloid R² / (2 z₀) above the rim |
| a rim held by a standing wall on one half and by a slope 60° off the plane's normal on the other | the full plate |
| a planar hole of a planar face | the plane (the operation, before any solver) |

## Cases

| Boundary | Continuity | Result |
|---|---|---|
| the open end of a lofted sheet (a circle) | G1 | a dome tangent to the sheet, trimmed over its plane |
| the open end of a sheet whose walls stand around the gap (a tube) | G1, G2 | a dome; it must not run back between the walls behind its rim |
| four boundary edges of sheets meeting at four corners | G0 to G3 per edge | an untrimmed patch over the rectangle |
| a section and the same section moved along two rails (four sides, any number of pieces) | G0 | the sweep of the section along the rails |
| a side and its copy, moved or scaled, the two others straight | G0 | the ruled surface between them |
| two opposite sides of any other shape, the two others straight | G0 | nearly the ruled surface between them, the nearer the narrower the fill (section 1) |
| four sides whose spanned surface folds, a fill of them not | any | the fill counted from the largest regular share of that surface |
| a hole Delete Face leaves in a sheet, its rim of lines and arcs | G2 | trimmed; at the joints of lines and arcs G1 holds up to the joint, G2 gives way there |
| a hole whose rim has corners where the faces beside do not agree | G1 | trimmed; G1 gives way at those corners over a relief, holds between them |
| a closed chain of sketch curves | G0 | the fairest surface through the curves |
| a chain with a sliver between two edges | G1 | the sliver holds position; the pieces either side meet across it |
| a corner of two pieces on one planar face (the V of a rim cut by a plane) | G0 | the fill leaves the corner in the wedge away from the face, continuing it, not folded back over it |
| any boundary with guides | as asked | drawn toward the guides by their strength |
| a chain that is not closed | | `NotClosed`, naming the loose end, what lies next to it and how far away (below) |
| a chain that branches | | `NotAChain`, naming the pieces that meet |
| a chain that folds over every plane it could be filled over, or lies on itself and encloses no area over any | | `NoDomain` |
| continuity the fill cannot meet (walls round a gap it would run back between) | | `ContinuityNotMet`, naming the piece |
| the fill folds over itself | | `Folds` |
| four sides, a chosen net | G0 to G3 per edge | the net on the four sides, its misses of G1 to G3 as warnings |
| no four sides, a chosen net | | `Net.NoSides` |
| two closed chains (a ring) the plane holds | G0 to G3 per edge | trimmed by both chains over the plane (section 8) |
| two closed chains the plane does not hold (a tube's piece, one outline to another behind it) | G0 to G3 per edge | the band, periodic round the ring and not trimmed (section 8) |
| by the thin plate: two closed chains | G0 to G3 per edge | the band of profiles (section 9.1) |
| by the thin plate: one chain over walls standing round its gap | G1 and up | the dome (section 9.2) |
| by the thin plate: one chain whose faces beside lean on its plane | G0 to G3 per edge | the height field (section 9.2) |
| by the thin plate, with guides | | `Parameter.GuidesWithThinPlate` |

**A boundary that stays open names its gap.** Of the loose ends the failure names the one whose gap is the smallest: the distance to the nearest other piece, over its whole range, where it is beyond the reach within which two ends meet (within one's own chain only the other loose end counts). The smallest gap is the one that was meant to be closed. If no loose end has such a gap, it names the first that lies on another piece. The position of the failure is the loose end, which the viewer marks; the objects are the piece with the loose end and the other piece.

| The loose end | Error (`Operation.Meow.…`, for a planar surface `Operation.Planar.…`) |
|---|---|
| lies beside another piece | `NotClosed.Apart`, with the distance: "an end of X lies 0.017 mm beside Y". Also a gap that only a straight segment could close, where a curved fill would have a crease along it (section 1) |
| lies on another piece that closes by itself (a whole circle) | `NotClosed.OnClosed`: a piece of the closed curve has to be picked ([boundary-pieces.md](boundary-pieces.md)). Also where the end lies at the place where the closed curve starts, so that three ends meet there: that is no branch |
| lies on another piece that is open | `NotClosed.OnPiece`: the pieces between the ends have to be picked |
| no other piece is left to measure against | `NotClosed` |

## Layers

| Crate | What |
|---|---|
| `pm-numerics` | the banded Cholesky decomposition (`SymmetricEnvelope`, exists); Gauss-Legendre points per cell for the energy, if the quadrature does not yet offer a fixed rule |
| `pm-geometry` | B-spline bases with derivatives (exists), `NurbsSurface` (exists), the third-order term of a surface along a curve on it |
| `pm-geometric-algorithms` | the fill itself: boundary pieces as geometry (curve and range, the surface beside with its PCurve, the side, the continuity), guides as curves; out: the `NurbsSurface`, the PCurve of every piece, the measured deviations; by meowNURBS (`meow_fill`) or by the thin plate (`thin_plate_fill`: the band of profiles, the height field, the dome, the full plate). No topology |
| `pm-operations` | the chain from edges and curves (order, direction, closing), the sheet body with tolerant edges, the error per piece |
| `pm-features` | the feature: references (boundary, continuity per piece, guides, strength), its fairing, names (the face `Fill`, its edges after the boundary) |
| `pm-protocol`, `pm-api` | the parameters and errors of the feature |
| UI | a feature module: the field of the boundary, the fairing, the continuity of each piece as a tag at it in the view (a click cycles G0, G1, G2, G3) and a setting for all pieces, the field of the guides with the strength (by meowNURBS only), the preview; i18n English and German |

The earlier implementation was one crate of operations with its own least squares; its tests are rebuilt here from the features of this kernel (the parts of the earlier code base have another file format):

| Earlier test | Checks |
|---|---|
| a fill turned over is seen to fold | the fold check (section 5) |
| the fill is drawn toward its guides loosely | the meaning of the strength (section 6) |
| the tangent fill of a disc's top is a dome | G1 to walls standing round the gap |
| the fill of a strip is not bumpy | the energy and the grid |
| a sliver between two edges is of its vertex | section 3, slivers |
| the fill between three arms of rounds does not fold | the reliefs at corners |
| the tangent cap of a rim of rounds does not run back through it | the dome must not dive |

Every part test checks validity, Knit of the fill with the sheet beside it, and the continuity at its edges by Evaluate › Continuity.

Freeform ([freeform.md](freeform.md), section 8) rebuilds Faces on the same pieces: the targets of continuity across a held Edge (`SurfaceDerivatives::matched_cross_derivative` in `pm-geometry`, of which this feature keeps its own copy until the cleanup moves it there), the kernel's rule of continuity on an Edge (`agrees_to_order_within`, `AnalysisEdgeRef::missed_continuity`), and, once built, the Vertex rule of section 3 and the solver for Edges through spans (Freeform's open point 1). Freeform's measurement of a G1 side meeting a G0 side at a corner (its State of the implementation) is the case the Vertex rule decides.

## Costs

For a grid of n_u × n_v spans of degree p the unknowns are (n_u + p)(n_v + p) control points per coordinate; the system is banded with half bandwidth about p (n_v + p) + p in the order of the shorter direction. The three coordinates share the matrix. Over a band (section 8) the half bandwidth is 2 p (n_v + p) + p in the order round the ring, twice that of a plane's grid of the same spans: neighbours round the ring lie up to twice as far apart there. A decomposition costs O(N b²) for N unknowns and band b, the memory N b values. At the largest grid of the earlier implementation (72 spans, degree 7): N ≈ 6200, b ≈ 560, about 2 · 10⁹ operations and 28 MB per decomposition. A pass decomposes at most once; a fill takes one pass per order plus one per round of the guides, on each grid it refines through. Over a rectangle or a band a pass is solved once more where the spanned surface is not regular (section 1); the spanned surface itself costs eight control points read per one written. The energy is assembled once per grid (Gauss points per cell, the basis values cached per direction).

A pass takes one decomposition per set of rows. What the energy counts from and the targets change the right-hand side only, so the passes from nothing and from the surface the sides span share one; each further order of continuity, and each time the guides find their nearest points again, needs its own.

## Stages

1. This document, signed off.
2. The fill over a plane, one closed chain, G0 and G1, with the fold check, as a function of `pm-geometric-algorithms` with its tests.
3. G2 and G3, and the compatibility rule at vertices (section 3).
4. Four corners over a rectangle.
5. The operation and the feature, protocol, UI (tab "Surfaces", the tags of the continuity, preview), part tests.
6. Guides.
7. Rings (section 8, built), open point 6 (Delete Face › Delete and Fill), if signed off.
8. The fairing thin plate (section 9), built.

## Open points

1. **Position never gives way.** The earlier implementation eased the positions about a joint (a line into an arc), rounded the joint off and left the edges by up to 0.007 mm there; held, the joint rippled the fill. Proposal: position is never relaxed (Knit and the tolerance model need the edges in the face); at an incompatibility of order 2 the conditions of order 2 and up give way and G1 holds. Whether a fill of continuous curvature can then hold G1 at a joint without ripples is the first thing stage 3 measures; if it cannot, the joint needs a rule of its own and this point comes back. **Built (2026-11-29):** the easing is gone and every joint is held, with a knot line through it as above (lines of two joints within a quarter span of each other are one). On the fixtures of the earlier code base, the fills that failed as `OffEdges` (off their edges by 2e-3 to 9e-3 at the joints, eased, for a bound of 1e-4) meet their edges: of eleven, six parts now build, three get past their fill, two fail as `Singular` (not analysed). Whether the held joints ripple the fill (the reason the earlier implementation eased them) is not measured yet.
2. **The tolerance of the fill.** A B-spline meets edges oblique to its grid only in least squares; the earlier implementation aimed for 2 · 10⁻⁶ of the size and accepted up to 10⁻³ of the size (0.1 mm on a fill of 100 mm) as tolerant edges. Proposal: the fill aims for the linear resolution and accepts at most a fixed tolerance of the fill, derived from the linear resolution, as the tolerance of its edges; over a rectangle (section 4) the boundary rows are the fitted edges and meet them to the accuracy of the fit. The value is to be decided.
3. **The length of a relief.** The earlier implementation gave way over 0.3 of the pieces' mean length per radian of the mismatch, at least 0.108, 0.162, 0.216 of it for the orders 1 to 3, a third of every piece kept in full continuity, the rows within a relief at a thousandth of their weight. These are measured values, not a rule. Proposal: derive the length from the mismatch and the curvature the fill may take to absorb it (the normal turns by the mismatch over the relief, with a curvature of the order of one over the size of the fill), with the grid's span as its lower bound. To be decided with measurements in stage 3. Until then, over a rectangle or a band, the width of the fill across the side stands for the piece met at the corner, and the mean counts at most as four widths, so that a strip gives way over its width and not over the root of its length (section 7). Along the side itself the piece still counts, not the whole side: a vertex that divides a long side near its corner shortens the relief there.
4. **Slivers.** The earlier implementation took a piece shorter than a quarter of a span for a sliver. Proposal: a piece whose samples cannot stand apart on the grid (shorter than one span) is of its vertex. A sliver then depends on the grid, which refines; to be checked that the result stays the same across refinements.
5. **Rings.** Built as section 8, to be confirmed. The earlier implementation filled the band with a solver of its own, about 30 further thresholds: the rows along the rims fitted as splines of their own with the rims' vertices as breaks, graded spans round the ring by the turn of the rims. Section 8 takes the band into the solver of the plane instead, so that the band is refined, measured and accepted by the same rules. The earlier implementation also fell back to the band where the fill over the plane failed for any other reason, and to a band of another fairing where the band failed; neither is taken over: a ring the plane holds whose fill fails there fails. **Measured (2026-12-15):** between a circle and, 60 away, a circle of radius 40 (no joints) the band holds the earlier band's volume to 4 · 10⁻⁶; between the circle and the square with rounds of 3 it holds 1.7 % less, the earlier fill lying 0.45 to 0.64 mm outside it at the middle of the band all round (0.12 mm more at the corners than at the sides). So the whole difference comes from the joints of the rim. A C2 surface follows a jump Δκ of curvature only with a third derivative of about Δκ / h over a stretch h of its row, and the mixed terms of the energy (S_uuv, S_uvv) carry that spike from the rim's row into the rows inside and across the band: the finer the spans about a joint, the larger the spike, hence the floor of the spans round the ring. The earlier band kept the spike out with rows of two spaces, the rim's row broken at its vertices and the rows between smooth. Tried and rejected: a transition strip at each joint, bounded by two knot lines of multiplicity p − 2 and left out of the energy, as wide as a quintic bridge from the line to the arc stays within the tolerance (h = √(tol / (0.002684 · Δκ)), 0.002684 the largest miss of that bridge over a unit width and a unit jump; narrower strips beside spans a hundred times longer leave a system too ill-conditioned to solve). Such a strip is a free hinge across the whole band, where the curvature may jump at no cost far from the rim too, and the band sagged by up to 7 mm. Open: the C2 equivalent of the two spaces, in which only the rows near the rim give way at a joint. The same rows are suspected in the five files of the tube (`thicken-ring-walls-of-a-tube-202400` and its copies): after its Fillets the face of the ring reaches 1.95 mm past its square rim onto the continuation of the band, which curls there to a radius of 0.37 mm by the rounds of the notch, and the Thicken of 2 mm has no offset there (`SurfaceEnds`); that this comes from the joints is not proven.
6. **Delete Face › Delete and Fill.** The earlier implementation offered a third option of Delete Face that closes every hole with a fill and knits the result back. Proposal: after stage 5, as an option of Delete Face built on the same operation; [delete-and-patch.md](delete-and-patch.md) excludes it so far.
7. **The plane of the domain.** The earlier implementation took the best-fit plane of the chain and, where it scored badly, tried tilted planes in steps and directions with a cost per tilt (five thresholds). Proposal: the plane is the one over which the projected chain keeps the most of its length without folding, found by an optimization over the normal instead of steps; a chain that folds over every plane fails with `NoDomain`. **Built (2026-11-29):** the score of a plane counts at every corner the wedge it shows (section 1, the wedge at a corner); the steps over the tilts are still those of the earlier implementation.
8. **The share of the plate.** c is the one constant that shapes the fill. The earlier implementation took c = 60 (on a square of 60 mm: the variation of curvature measured on the surface lowest about there, its peaks less than half of those of the third derivatives alone). Proposal: keep it as a named constant of the energy with this meaning, not a setting of the feature.
9. **Refinement (section 7), to be measured:** whether halving by the direction of the piece converges for edges oblique to the grid, and how long a fill that cannot meet its tolerance takes to reach the cost limit.
10. **The thin plate's thresholds (section 9).** The thin plate keeps the earlier fill's case split and thresholds: the height field where the faces lean on the plane at more than a cosine of 0.2, the dome where the walls stand within 0.7 rad of its normal, the dome's derivative across twice the wall's direction, the soft rows of the height field, the band's speed of a quarter of the chord and its easings at vertices. They are what the translation of the old parts needs; their rule, together with those of meowNURBS, is the target of the cleanup. The earlier fill's minimum curvature and minimum variation (the height field of another energy) are not built.
11. **What the energy counts from (section 1), to be confirmed by the user.** Its limits: over a plane nothing is spanned, so a boundary of three, five or more corners keeps the flattening the rule removes over a rectangle, and so does a rectangle whose side has a small extra corner. Between two sides that differ over lengths shorter than the width the fill is not the ruled surface (the price, in section 1). A section whose two copies agree by less than a quarter is not turned. The thin plate (section 9) counts its energy from the plane by its definition and flattens such a section as before.
12. **Rounding beside very uneven intervals.** The same boundary moved elsewhere gives the same fill up to rounding only, and the entries of the system beside a narrow interval are larger than those of a wide one by the fifth power of the ratio of their lengths. Moved by 1136, the control points of a strip, a ring and a flat rectangle with corners of radius 0.5 differ by 10⁻¹² to 6 · 10⁻⁹, those of the fill of eight pieces of a cut loft, 88 wide with intervals from 0.1 to 5.8, by 3.6 · 10⁻⁴ (by 2.7 · 10⁻⁴ when moved by 1 only; 8.1 · 10⁻³ before the pull of section 1 was taken out). That is below the tolerance of an Edge, but two copies of a part should not differ by it. To look at: scaled unknowns, the order of elimination, the rounding of the energy's entries themselves.
13. **Known limit: a short piece where a split arc turns back sharply.** A chain of twelve pieces over a plane, 26 mm in size, in which an arc split in two turns back onto the next edge over a piece of 0.017 mm, so that the tangent plane of its sides turns by 53° there. Two such fills held to position only are refused with `Operation.Meow.Folds`, one that holds the curvature at two of its pieces with `Operation.Meow.OffEdges`; the kernel never builds one with a fold. All three were built before each miss was attributed to an interval and the spans along a strip got their own number (69 × 77 and 70 × 84 points). The cause is not known. Measured: the refinement puts its knots at the short piece. The boundary of one of the three, read out of the kernel, with five of its curves replaced by splines through 801 of their points, is built by the same solver outside the kernel, 0.00014 mm off its edges, and the solver of before builds it there 0.0005 mm off; where the kernel's own run leaves this one was not found. A refusal takes 16 to 22 s of processor time, where building took 1.3 to 2.8 s: 5 to 13 s for the grids it tries, the rest for the surface of the bends on each of them, since these rims have bent joints too.
14. **A fill is not yet judged by the angle and the curvature its sides ask for.** The refinement of section 7 follows the position, and the tangent plane up to what is still accepted. So how near a fill comes to the normal and the curvature of the Faces beside depends on the intervals that the position asks for. Proposal: refine until the normal is within 0.01° and the curvature within 0.5 % wherever a side asks for them, the limits that the continuity of a joint has everywhere else (`JOINT_LIMITS`), measured between the samples too. Measured on the fill of section 7's table: on its last grid both G3 sides are within these limits almost everywhere, but beside a corner that contradicts them the fill has to give way (over the last 6 mm by up to 3 % of the curvature), and refining by the limits does not end there: at G2 the grid grew to 135 intervals along the side, at G3 to 883. Missing: a zone beside each such corner, known from the boundary alone before the refinement begins, within which only the position is held and nothing is halved for the curvature. The reliefs of section 3 are where it belongs. The square law of the weight (section 7) is what such a refinement needs of the solver: narrow intervals at one place no longer loosen the normal and the curvature elsewhere.
15. **A narrow step of the curvature on the knot line of a joint.** Where a line of a side meets an arc, the curvature of the fill is continuous over the knot line there, but within 0.1 mm of it the Gaussian curvature can change by about 2 % of its range over the fill, which a map of the curvature shows as a small ragged spot.
16. **A fine ripple stays beside a bent joint where the largest grid is reached before its spans are even** (section "The bends no smooth surface follows"). It takes a rim held in position only that runs straight on over the plane and bends across it. Seen on the fill of eight pieces, 88 wide, whose rim bends by 0.03 to 0.08 (as a slope) at its joints: the mean curvature swings back and forth in a checkered pattern in the four corners, by up to 0.16 per mm right at the joints, while 98 % of the fill stays within 0.002 per mm. The rim itself is met within 0.0007 mm. In smaller fills even spans take the ripple away; whether a larger grid would do so here is not tested.
17. **Weak ripples at the narrow ends of a fill.** A fill of seven edges, 14 mm in size, held to the tangent plane at two of them and running out into a narrow tip at each end (the part `keep-a-tangent-fill-regular-beyond-a-seven-edge-opening`), shows weak ripples of the curvature at both tips. They were there before the present rules, in the same places and a little narrower. The cause is not known.

## What a full solver in its place taught

A solver that was to replace the refined fill altogether was built and given up (December 2026). It looked for the net of the fewest control points that makes ∫ \|∇h\|² least under the conditions along the sides, and added spans until every condition held. The light net above is the part of it that was worth keeping. Before anyone starts it again:

- **A condition without a limit on its cost wrecks the fill.** Where a side asks for something the outline contradicts, the search paid any price for it. One real outline with G3 had an exact net of 12 control points in G1 and G2; the search went on for G3 and ended at an unrest of 1405 against 0.12 for the refined fill. That is why a missed condition refuses a light net instead of bending it.
- **Parameters slide.** The energy of the surface does not say how the lines of the net run in it, so the points drift within the surface. It takes a second, weaker energy over the parameters to hold them, and that one moves the shape as well.
- **The choice between nets jumps.** When an outline changes slowly, the net with the fewest points changes at some moment, and the surface with it: 0.17 mm square to the surface and 1.7 mm along it on two sides whose joints drift apart, 0.11 mm on a strip held in G3.
- **Easing the conditions at corners made it worse**, by 4 to 17 times in the measurements of that time. A corner whose sides contradict each other needs a rule for what gives way (section 3), not a weaker weight.
- **The surface the sides span is only a good start where it is itself calm.** Between 0.6 and 2.8 times the unrest of the fill it helped, on folding outlines it had more than 4600 times as much and pulled the fill into the fold.
- **An energy has to be summed between all knots,** also those of a surface that is subtracted from it. Across a knot the rate of the curvature has a kink, and places laid for a smooth function miss it.
- **It took too long:** 0.4 to 4.2 s on the real parts against 0.02 to 0.10 s for the refined fill, for a gain in unrest of 5 to 6 % on two parts and a loss on two others.

## What the earlier implementation decided case by case

The fairing module of the earlier code base had 103 named thresholds, of which about 50 concern meowNURBS and its band, several of them justified by a single bug report. They are not taken over. Each is either part of a rule above (the side of the face, the order of a vertex, the tolerance of a level, the refinement), or of an open point above, or not needed:

- `lay_over`, `lay_away`, `credible`: the side of a G1 target and how far a derivative leans away from the edge. Here the side follows from the orientation of the edge (section 2), and the target keeps its length. Whether the dome over walls round a gap then forms without the lean is measured in stage 2; the earlier implementation also lengthened the target to the arc of a circle over the same chord (θ / sin θ), which is a geometric rule and stays a candidate.
- `fit_angle`, `fit_order`, `fit_rate`, `joint_turn`, `corner_angle`, `side_corner`, `kink_angle`, `kink_kept`: thresholds for corners, joints and kinks. Here the tolerances of the levels of continuity and the angular tolerance (sections 3 and 4).
- `joint_merge`, `theirs_spans`, `relief_*`, `ramp_round`: the knot lines of the joints, the reach and weight of the reliefs. Open point 3.
- `far_off`, `far_dev`, `g1_fail`, `dive`: refusals. Here the tolerances of section 5 and the fold check.
- `spans_*`, `samples_per_span`: the refinement. Named constants of the grid with their costs.
