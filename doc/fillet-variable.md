# Variable fillet: courses of the cross section along a run

Status: signed off, not built.

This document specifies the variable fillet and the rule it rests on: every value of a cross section (the radius, the rho of a conic, the width of a chord-width fillet, the offsets of a chamfer) may be a course along a run of Edges, and the cross section at a place is the cross section of the constant blend with the values at that place. The full round ([fillet-full-round.md](fillet-full-round.md)) and the profiles "curvature continuous" and "chord width" ([fillet-profiles.md](fillet-profiles.md)) build on the same rule. The rules for the band, its ends, joints, runouts and corners are those of the rules of Vertex, Edge and Face, the rule of the end of a chain, the rule of the joints of a blend and the rule of the run-out of a blend. This document says which inputs of those rules a course changes, and names the two statements of them that a course does change (section "How the signed-off rules take a course").

## Goal

**Old files.** The earlier application has the fillet type "Variable radius" (`filletType: "variable"`).

- It takes one picked Edge and a start and an end radius (`radii: [r0, r1]`, both > 0, else the feature failed).
- The radius runs linearly by arc length along the Edge, from the end nearer the pick point, and holds the end values on the Edges that tangent propagation adds (`fw_ops::blend::arrange::free::Law::Between`).
- The ball's centre lies in the plane across the Edge, and the section is the arc about that centre between the two contacts (`fw_algo::blend_surface`: "the arc about c").
- With a conic profile each end may have its own rho (`rhos`). With the chord-width profile the two values are widths, converted to radii once with the angle of the Faces at the middle of the Edge. With the curvature-continuous profile both radii are multiplied by the spring ratio, and `shape` and `g3` stay constant. A conic rho together with the curvature-continuous profile was refused.
- The corpus of old files has 4 variable fillets, all with the circular profile: `part-192720` F60 with `radii: [3, 1]`, `part-232036` F22 with `[1, 5.52]`, `part-232153` F22 with `[1, 4.1]` and `fillet-beside-a-large-chamfer-closed-192536` F60 with `[6, 1]`. The translator rejects them today (`TranslationError::Unsupported`).

**Kernel today.**

- pm-geometry knows courses: `Law::Constant`, `Law::Linear` over the fraction of the arc length of an Edge, and `Law::Part`. `BlendSection` carries them, but the fillet feature passes only constant radii.
- The procedural surface (`BlendSurface`) defines the cross section of a varying radius as the envelope of the balls: the circle in which neighbouring balls meet, in the plane across the motion of the ball, off the ball's centre by r·r′ over the speed of the centre (`Build::circle_of` in `blend_build/section.rs`). For a linear radius between two planes along a straight Edge that envelope is a right circular cone (the design notes).
- A `Law::Linear` with an inner sample fails with `NoSection` at the sample: the envelope's circle jumps where the slope does (the design notes).
- What else does not hold is listed under "Found in the kernel".

**Goal.** One rule for a value of a cross section that varies:

- It works on every support and every chain the constant fillet takes.
- The old variable fillet follows from it as one case.
- A constant course is today's blend, folds where today's blend folds, and keeps every result of every existing part test.

## Principle

### 1. A cross section is a ball and a curve

Every fillet profile is a ball and a curve between the ball's contacts with the supports. The profiles differ in what fixes the ball and in what the curve is:

| Profile | The ball at a place | The curve between the contacts | Document |
|---|---|---|---|
| circular | radius r given | the arc of the ball (Principle 3) | this one |
| conic | radius r given | the rational quadratic through the contacts with rho, tangent to the supports | [conic-fillet.md](conic-fillet.md) |
| curvature continuous | radius r·q(shape) given | two transitions and a middle arc, G2 (G3) to the supports | [fillet-profiles.md](fillet-profiles.md) |
| chord width | solved: its contacts lie w apart | the arc of the ball | [fillet-profiles.md](fillet-profiles.md) |
| full round | solved: it touches a third support | the arc of the ball through the three contacts | [fillet-full-round.md](fillet-full-round.md) |
| chamfer (for comparison) | none: two offsets, or two contacts measured from the Edge ([chamfer-lengths.md](chamfer-lengths.md)) | the line between the contacts | the design notes |

The values a user gives (r, w, rho, offsets) are the **values of the section**. Each of them may be a course.

### 2. A course is a value at every place of a run

**The run.** A run is a path of Edges of the Body in which each goes on into the next at their common Vertex by the rule of the propagation (`continues_within` of phase A, with the kink of the propagation; `continues` between the Edges given where propagation is off): the Edges of the set and the Edges propagation reaches from them. A closed run has no ends. A closed Edge that goes on into itself at its Vertex is a closed run of one Edge, closed at that Vertex: the same run as the ring Edge on the same Curve, and the two give the same band. Whether an Edge goes on into another is asked of their ends at the Vertex, and the two ends of one closed Edge there are two ends like any others; the chain of the blend over such an Edge is closed as well (the rule of the joints of a blend, "The two ends of a closed Edge at its Vertex"). The run is formed with the largest size of the set (the set's value and all its control values, `BlendSection::max_size`) as the lever that turns an angle into a distance, as today's chain is, so it exists before any value at a place is known.

The run is not the chain. A chain of the blend (the rule of the joints of a blend) is a stretch of a run over which the band has common cross sections: a run-out inside an Edge (the rule of the run-out of a blend) and a mitre between two Edges whose balls do not meet (Proposal G) cut the band, not the course. So the values on both sides of such a place are those of one course.

The run is made of the Edges phase A keeps for the blend and links, and of the pieces phase A splits one of them into. An Edge on which no blend can be built (smooth, laminar) is not kept, so it is on no run: it ends the runs beside it, and each of them has a course of its own from the control places on it.

**The place.** A place is a point of an Edge of the run. The **ball at a place** is the ball of the constant fillet with the values at that place: its centre lies in the plane across the Edge at that point (the plane of today's system of the cross section, `Build::section_plane`), and it touches both supports.

**The course.** A course gives one value at every place:

- **Control places** carry given values. A control place is a Vertex of an Edge of the run, or a place inside such an Edge at a fraction q (0 < q < 1) of its arc length, measured from one of its Vertices. On a ring Edge, which has no Vertex, q is measured from the start of the range of the Edge, and 0 ≤ q < 1: every point of a ring is inside it, the start of its range too, and q = 1 is that same place.
- **Control places follow each other along the run in the order of their places**, whatever order they are given in.
- **Between two control places that follow each other along the run**, the value depends on those two alone, by the share t of the arc length of the run between them:
  - *Straight:* v = v₀ + (v₁ − v₀)·t.
  - *Smooth:* v = v₀ + (v₁ − v₀)·(3t² − 2t³), the cubic with slope zero at both control places.
- **Beyond the outermost control places, inside the run,** the value is held. This covers the Edges that propagation adds beyond them.
- **Beyond an end of the run** there is no Edge and no place. Where the band is continued there to reach a cap or a mitre, it is the continuation of its last piece: the Surface of that piece runs on, with the course as the polynomial it is on that piece (the constant of a held stretch, the line or the cubic otherwise).
- A run without a control place has the set's value everywhere. A run with one control place has that value everywhere. On a closed run the control places follow each other around it, and nothing is held.
- **Around a closed run** a place has the share of the arc length of the run from the place where the run closes: its first Vertex, or the start of the range of a ring Edge alone. A share and the same share plus one run are one place. The stretch from the last control place to the first goes on over the place where the run closes, and so does the piece of the band on it. A piece records its part of the course as an arc of the run (`RunCourse::part`): the share at its start and the share at its end, which lies after the start along the run and before it against the run, by at most one run; where the piece crosses the place where the run closes, its end is a run further on that side. With one control place the piece is the whole run. Whatever asks a part for its stretch or its middle counts around the run.

What follows:

1. **A course is local.** A control value changes the course between its two neighbours only.
2. **A course stays between its control values.** Both transitions are monotone between two control places. So the range of a course is the range of its control values, the feature checks it on the numbers the user gave, and a course is 0 only at a control place with the value 0 or between two of them.
3. **A smooth course is stationary at every control place.** That is what joins it to a held stretch without a break, and what makes the band tangent across a control place wherever the user put one (Principle 6).
4. **Places are topological:** a Vertex, or an Edge with a fraction from a named Vertex. A course depends neither on the direction of an Edge or of the run nor on the parametrisation of a Curve, and a place stays where the user put it when an earlier feature changes the length of another Edge of the run.
5. **A Vertex without a value is a place like any other:** its value is interpolated or held. Such Vertices are the inner Vertices of a tangent run, the ends of propagated Edges, and a Vertex that an earlier feature put on a picked Edge. So a course over a run of a line, an arc and a line, with values only at its two ends, varies over the whole run.

### 3. The cross section at a place depends on the values there, not on their rates

**The cross section at a place is the cross section of the constant blend with the values at that place: the ball of the place, its contacts, and the curve of the profile between them, in the plane of the ball's centre and the contacts. For the circle it is the arc of the great circle through the two contacts.** With three contacts (the full round) it is the one circle on the ball through all three.

This is the definition the old files have: the ball is frozen at each place and its arc taken. It is not the envelope of the balls (see "Rejected"); for a constant radius the two are the same circle.

Why this rule:

1. **The band is tangent to its supports for every course.** At a contact A the arc is tangent to the ball, and the ball is tangent to the support, so the arc's direction lies in the tangent plane of the support. The contact curve A(s) lies on the support, so its direction lies there too. The two span the tangent plane of the band at A wherever the contact curve runs across the section, which it does wherever the band has a width.
2. **Two pieces with the same values at a place share their cross section there.** The section depends on the ball and the supports alone. So at every Vertex of a run and at every control place the band is closed without a rule of its own, and the joint rule of the rule of the joints of a blend (a common cross section) applies as written. The envelope has a gap there instead: its circle depends on the rate.
3. **Everything that asks for the cross section of the ball at a place gets the cross section of a constant blend.** This covers the cap points, the walls, the mitres, the runout and the corners (section "How the signed-off rules take a course").
4. **A section through a control place measures what the user entered:** a circular arc of the radius given there, in the plane across the Edge wherever the supports are symmetric to it.
5. **A constant course is today's blend.** For a constant radius the centre moves across the plane of its centre and contacts, so that plane is the plane of today's circle.

**What the rule costs.**

- **The band is not tangent to the ball between the contacts.** It lies inside the balls of the places beside it, by about 0.09·r·r′² in the middle of a section between perpendicular planes, r′ being the rate of the radius by arc length (the middle of the arc lies (√2 − 1)²·r·r′²/2 inside the ball of the place beside it that covers it most). For r = 4 mm and r′ = 0.15 that is about 8 µm. The difference to the envelope is of this order.
- **The exact cone is lost.** The envelope of a linear radius between two planes along a straight Edge is a right circular cone, which the kernel has as `Cone`. The frozen band there is a cone over a circle that stands oblique to its axis (section "Representation of the surfaces").
- **The plane of the section needs two contacts apart.** Where the contacts fall together (a run-out where the supports become tangent) the plane is the limit of the planes beside it. For a constant radius that is today's limit section (`RunOutSection`). A course that varies at such an end is a case of its own (case 17).

### 4. One Face per piece on which the course is one polynomial

**A control place inside an Edge is a Vertex of the band: the Edge is split there, as phase A splits an Edge at a place where the blend runs out (`split_at`). A piece of the band is the blend of one Edge of the run between two Vertices, and on it every course is one polynomial: a constant, a line, the cubic of a smooth transition, or a part of one of them.**

- The two pieces at a control place share their cross section and meet in a joint (Principle 3).
- The fit of the blend surface along the Edge joins its quintic pieces C3 (`Pieces::interpolating`), so it holds a course only as far as the course is smooth. A course that is one polynomial per Surface is. A straight course kinks at a control place, and a smooth one jumps in its second derivative there; neither lies inside a Surface.
- The split depends on where the control places are, not on their values. So the Faces of the band and their names do not change while a control value is dragged, not even through the value at which a straight course has no kink.
- Faces that the split leaves on one Surface merge as today (`Regeneration::merge_blended`): two neighbouring pieces with one constant value fold to one cylinder or torus and become one Face. So a course whose control values are all equal gives today's fillet.

### 5. What asks for the radius asks the ball at its place

Every construction after the run is formed that today takes "the radius" of a chain takes the value of the course at the place of its ball:

- the gap of a joint and the [side of an Edge](edge-side.md): the opening times the radius at the Vertex or at the place;
- the cap points P: the first place of the walked Edge at which the ball that touches the support there also touches the other support, the ball being the one of its own place;
- the points X and Y of a mitre: the ball of each blend at the place where it touches the other's support;
- the sphere corner: one ball that is the ball of every blend at its place.

Where the place itself depends on the point sought (P, X, Y), the place is an unknown of the solve and "the radius is the value of the course at the place of this centre" is one more equation. Where the piece is constant there, the place drops out and the solve is today's (`LiftedCurve::first_reaching` with a constant lift, `MeetingPoint::at_distances`): the special case, tested against the general one.

### 6. Where the band is tangent across a cross section, and where it creases

Two pieces that share a cross section are tangent to each other along it where the family of balls passes the section without a kink. The family is the path of the centre together with the radius, so:

| At the common cross section | The two pieces |
|---|---|
| the course is stationary on both sides (every control place of a smooth course, every place of a held stretch) | tangent, whatever the run and the supports do there |
| the course has one slope on both sides, and neither the run nor a support changes its curvature there (a Vertex an earlier feature put on a line or an arc) | tangent |
| the course has one slope r′ ≠ 0 on both sides, and the curvature of the run or of a support jumps by Δκ there (a line and an arc at a Vertex without a value, a change of support onto a Face of another curvature) | creased inside the band by an angle of the order r′·r·Δκ, tangent at both contacts |
| the slope of the course jumps by Δr′ (a control place of a straight course) | creased inside the band by an angle of the order Δr′, tangent at both contacts |

The crease is a property of the balls, not of the frozen arc: with a slope r′ the centre moves along the run and toward the Edge at once, the first share changes with the curvature and the second does not, so the direction of the motion jumps. The envelope has a gap of the same order at the same places.

Whether the Edge between the two Faces is smooth, which its flag records, follows from the table by construction only where both pieces are the arc of a ball of one constant radius (`BlendSection::constant_size`): the Edge is tangent by the first row; so is the Edge to the sphere of a corner, whose ball is theirs. There the flag is set without a measurement, since a joint within the tolerance of its Edge is tangent though its normals may differ by more than the measurement admits. A constant width is no such piece, as its ball changes its radius with the opening of the supports, nor is a conic or another curve of the section, whose normal is not its radius. Every other Edge of a cross section is measured as every new Edge is (`FaceAlgorithmsEdgeRef::joins_smoothly_along`, `joins_across_the_section` in `stitch.rs`): which row holds there, and by how much the band creases, depends on r′, r and Δκ, and two chords are tangent where their planes agree. The operations after the fillet rely on the flag: Hollow takes a smooth Edge between two Faces moved by one distance to its image without a measurement, and decides a creased one by its ends: its image under one Face lies on the offset of the other by the distance times 1 − cos α and the bend of that offset, so where the crease closes at the ends of the Edge, as between two pieces, the image is the new Edge as far as its plan holds it within the largest local tolerance, and otherwise it intersects the two offsets ([hollow.md](hollow.md#principle)). Its image under one Face lies off the image under the other by the distance times α, 0.06 mm on a crease of 0.03 rad moved by 2 mm, which no tolerance holds. A user who wants the band tangent across a Vertex of the run gives that Vertex a value and chooses the smooth transition.

For the example of case 8 (a line of 20 mm, a quarter arc of radius 10 mm and a line of 20 mm, the radius of the fillet running from 2 mm to 5 mm over the run of 56 mm, straight) the crease at the first joint is about 0.4°: r′ ≈ 0.054, r ≈ 3.1 mm, Δκ = 0.1/mm, times the share 0.41 by which the middle of the arc moves across itself when the radius grows.

### 7. The values have ranges

- **Radius and chord width** are at least 0. A control place with the value 0, as given, is an **apex**: both contact curves meet the Edge there and the band closes in a point (case 11). A value that is neither 0 as given nor certainly above the minimum size of its Edge fails with `TooSmall`.
- **Rho** lies in (0, 1).
- **Who checks.** A course lies between its control values (Principle 2), so the feature checks the control values, and phase A the minimum size.

## How the signed-off rules take a course

Each row was read against the rule's document and the code. "Changes" names what a course changes in the inputs; the last two rows are the two statements a course changes.

| Rule | Where | What a course changes | What follows unchanged |
|---|---|---|---|
| The band is closed before it is sewn: the walk of the rim, the stretches, the turns, the wall, the sections | the rules of Vertex, Edge and Face | nothing: the walk asks the band for its contact curves and cross sections | the five rules and both tables |
| Chain end: the wall, the cap points P, the turns Q, the plane of the cross section as the wall where no Face ends the Edge | the rule of the end of a chain, the rules of Vertex, Edge and Face | a cap point is the ball of its own place, before or beyond the end of the chain (Principle 5); beyond the end the last piece is continued (Principle 2). `cap_points` takes the section of the piece instead of `constant_offsets()` | the rule; `LiftedCurve::first_reaching` with a constant lift where the piece is constant there |
| Joint: a common cross section; the gap is the opening times the radius against the largest local tolerance | the rule of the joints of a blend, Rule and Proposal G | the radius is the value at the Vertex; a control place inside an Edge is a joint at a new Vertex (Principle 4) | the rule and Proposal G (joint or mitre) |
| Change of support across a smooth Edge, and the minimum size of a part between two changes (Proposal M) | the rule of the joints of a blend | nothing in the rule. The two parts are creased where the course varies across a change onto a Face of another curvature (Principle 6) | the rule |
| The minimum size of an object: a place not certainly farther than the minimum size from a Vertex is the Vertex, two places that near are one | the rule of the run-out of a blend, consequence 3 | it applies to control places: such a control place is the Vertex or the other place; two different values there are an error | the rule |
| Runout | the rule of the run-out of a blend | an apex is a place where both contact curves meet the Edge (consequence 2: a point); it is given by the course, not searched (Algorithm, step 6). The ball of the side test is the ball of the place | rows 1 to 13; a run-out is no joint |
| Several blends at one Vertex: X, Y, P, mitres | the rules of Vertex, Edge and Face | X and Y are solved with the ball at its place (Principle 5) | the mitres and their rule |
| Sphere corner: three or more blends of one convexity and one constant radius | the rules of Vertex, Edge and Face | "one constant radius" is asked of the pieces that end at the Vertex: each is constant with the same value. A piece whose course varies there has no common ball with the others | the rule; every other corner stays `Unsupported.Vertex` until the corner patch (the rule of a blend at a Vertex, a draft) |
| Overflow: cliff edge, notch, `KeepEdge`, `KeepSurface` | the rules of Vertex, Edge and Face, the rule of the joints of a blend | the ball that rolls along a cliff edge has the radius of its place | the table of overflows |
| `ChainConflict`: Edges of different sets that continue each other | `links` in phase A | the sections compared carry their courses: sets with different courses conflict as sets with different radii do | as today |
| Older rounds rebuilt around a new one | `reblend.rs` | nothing: an older round whose section is not constant is not rebuilt, as today (`constant_size()` is empty) | as today |
| Folding: cylinder, torus, sphere, extrusion and sweep of a conic | `Surface::folded_blend` | a piece with a constant course folds as today; a varying one does not (`NotFolded::CourseNotConstant`) | as today |
| **Changed:** the Edge of a cross section between two pieces is smooth | the rules of Vertex, Edge and Face, table "Edges" and "Stretches" | it is smooth where measured so (Principle 6); between two constant pieces it is, as today | – |
| **Not extended:** the band that folds is the part of the envelope of the balls that no other ball covers (signed off, not built) | the rule of the joints of a blend, "The band of a blend that folds over the part it keeps" | the band of a varying piece is not the envelope, so that statement holds for constant pieces only. The fold itself is found as today: `band_folds` reads the motion of the fitted band across the plane of its section and needs no envelope. A varying piece that folds fails with `TooBig`, as every fold does today | `band_folds`, `TooBig` |

## Cases

The cases follow from four questions: where the control places lie, how the course runs between and beyond them, which values it takes, and what the run does there.

| No. | Case | Consequence of the rule | Result |
|---|---|---|---|
| 1 | no control place | constant course, the set's value | today's fillet, folded where today's is |
| 2 | control places, all values equal | every piece constant with one value; the pieces on one Surface merge | as 1; the special case "constant" is tested against it |
| 3 | one control place | constant course, that value | as 1 |
| 4 | two Vertex values on one Edge, straight (the old file) | linear between them, held on propagated Edges | one Face per Edge of the run; the Edges at the two Vertices creased where a propagated Edge follows (Δr′) |
| 5 | as 4, smooth | the cubic with slope zero at both ends | one Face per Edge; tangent into the held pieces |
| 6 | a control place inside an Edge, straight | the Edge is split there, joint with a common cross section | two Faces on that Edge; the Edge between them creased where the slopes differ, tangent where the three values lie on one line |
| 7 | as 6, smooth | the same split; the course stationary at the place | two Faces; the Edge between them tangent |
| 8 | values only at the ends of a tangent run (line, arc, line) | interpolated over the run; the inner Vertices are places | one Face per Edge; at the joints of line and arc a crease of the order r′·r·Δκ (Principle 6) |
| 9 | as 8, with a value at each inner Vertex, smooth | the course stationary at every Vertex | one Face per Edge, tangent at every joint |
| 10 | closed run (a ring of tangent Edges, or a ring Edge) | the control places follow each other around it | nothing held; a ring Edge is split at its control places |
| 11 | the value 0 at a Vertex at the end of the run | apex: both contact curves meet the Edge at the Vertex | a three-sided Face that ends in the point (the rule of the run-out of a blend, row 5) |
| 12 | the value 0 at a control place inside the run | apex; a run-out is no joint | two pieces, each ending in the point (rows 3 and 4 there) |
| 13 | the value 0 at two control places that follow each other | the course is 0 between them | no band on that stretch; the Edge stays |
| 14 | a control value neither 0 as given nor certainly above the minimum size | – | `TooSmall(edge)` |
| 15 | a control value below 0, or a rho outside (0, 1) | out of range | `LengthNegative`, `ConicShapeOutOfRange` (the feature) |
| 16 | an open end of the run where the course arrives with a slope, and the cap lies before or beyond the end | the cap point is the ball of its own place; beyond the end the last piece is continued | one Face up to the cap; no piece of its own |
| 17 | the supports become tangent at an end of a piece whose course varies there | the plane of the section is the limit of the planes beside it | not in the first build: `Unsupported.RunOut(edge)` |
| 18 | two runs of one set meet at a Vertex in a mitre | each run has its own course; a Vertex control gives both its value | the mitre, X and Y with each ball at its place |
| 19 | three or more blends at a Vertex, every piece there constant with one value | the sphere corner | as today |
| 20 | as 19, a course varies at the Vertex or the values differ | no common ball | `Unsupported.Vertex` until the corner patch |
| 21 | a control place on an Edge that is on no run of the set (propagation switched off, a consumed Edge) | the place has no run | `ControlOffRun` |
| 22 | two control places not certainly farther than the minimum size from each other, or one that near to a Vertex | one place | equal values: one control; different values: `ControlsCoincide` |
| 23 | an Edge of another set continues the run | `ChainConflict` | as today |
| 24 | the course varies along a cliff edge | the ball rolls along the cliff with the radius of its place | the overflow table |
| 25 | a conic with a rho course and a radius course | each value its own course over the same places | the conic of [conic-fillet.md](conic-fillet.md) at each place: with a constant rho the procedural surface of the conic ([fillet-profiles.md](fillet-profiles.md), stage 4); a rho that varies changes the shape of the conic in its frame and fails with `Unsupported.Surface` |
| 26 | a straight Edge between two planes, straight radius course (the old domain) | every section lies in the plane across the Edge | procedural; the Surface is a cone over a circle oblique to its axis |
| 27 | an Edge on which no blend can be built (smooth, laminar) between Edges of the set, or a run-out inside an Edge of the run | the Edge without a blend is on no run and ends the runs beside it; across a run-out inside an Edge the course runs on by arc length | the band is cut there; beyond a run-out the values are those of the course; beyond an Edge without a blend those of the course of the other run, the set's value where no control place lies on it |
| 28 | the band of a varying piece folds | `band_folds` | `TooBig(edge, t)` |
| 29 | a closed Edge with one Vertex at which it goes on into itself (a rim whose circle has a Vertex) | a closed run of one Edge that closes at the Vertex, the same run as the ring Edge on its Curve; its end goes on into its start | the band of the ring Edge, split at the Vertex as at every Vertex of a run; without a control place one Face around, as on the ring |
| 30 | one control place on a closed run | that value everywhere (case 3) | a ring Edge is split at the place into a closed Edge; one Face around the run, whose cross section at the place joins it to itself, separates nothing and goes: the Edges of the constant round on the ring |
| 31 | a control place at the start of the range of a ring Edge (q = 0) | the place where the run closes, a place of the ring like any other | the ring is split there; the piece before it ends a run further |
| 32 | control places given in another order than that of their places along the run | the course takes them in the order of their places | as if given in that order |

## Feature definition

The variable fillet is not a feature of its own. A set of the fillet feature gets control places, and a constant set is a set without them. The full round is a different kind of fillet ([fillet-full-round.md](fillet-full-round.md)).

```
FilletFeature { header, kind: FilletKind, propagation, overflow }
FilletKind::Sets { sets: Vec<FilletSet>, size: SizeKind, cross_section, transition: Transition }
FilletKind::FullRound(…)
FilletSet { targets: Vec<Reference>, size: f64, controls: Vec<FilletControl> }
FilletControl { place: ControlPlace, size: Option<f64>, rho: Option<f64> }
ControlPlace::Vertex(Reference) | ControlPlace::Along { edge: Reference, from: Option<Reference>, fraction: f64 }
Transition::Straight | Transition::Smooth
```

`FilletKind`, `SizeKind` (radius or chord width) and the renaming of today's `FilletSet::radius` to `size` come from [fillet-full-round.md](fillet-full-round.md) and [fillet-profiles.md](fillet-profiles.md); with `SizeKind::Radius` every size below is a radius.

| Field | Meaning | Range, unit | Default |
|---|---|---|---|
| `FilletSet::size` | the value of a run of the set without a control place for the size | mm, > 0 | as today |
| `FilletSet::controls` | the control places of the set, in the order the user added them | each place at most once | empty (constant) |
| `FilletControl::size` | the size there; none: the size course has no control here | mm, ≥ 0 | – |
| `FilletControl::rho` | a conic's rho there; none: the rho course has no control here (the set's rho holds where no control gives one) | (0, 1) | – |
| `ControlPlace::Vertex` | a Vertex of an Edge of the set, or of an Edge the run propagates to | reference to a Vertex | – |
| `ControlPlace::Along::edge` | an Edge of the set, or an Edge the run propagates to | reference to an Edge | – |
| `ControlPlace::Along::from` | the Vertex q is measured from; none only on a ring Edge (from the start of its range) | reference to a Vertex of `edge` | the first Vertex of the Edge when the user adds the place |
| `ControlPlace::Along::fraction` | q, the fraction of the arc length of the referenced Edge from `from` | (0, 1); [0, 1) on a ring Edge (no `from`); no unit (the UI shows %) | `DEFAULT_CONTROL_FRACTION` = 0.5, the middle of the Edge |
| `FilletKind::Sets::transition` | straight or smooth between control places, for every course of the feature | – | `Straight` |

A control gives a value per parameter of the cross section. A parameter the cross section does not have (a rho on a circular section) is kept and not read, so switching the cross section back and forth keeps what the user entered.

**References and naming.**

- A `ControlPlace::Along` refers to the Edge as the user picked it. If an earlier feature splits that Edge, the reference resolves to several Edges, and q is measured along all of them from `from`. The place does not move to one of the pieces.
- A `ControlPlace::Vertex` whose Vertex is gone, or an `Along` whose `from` is gone, fails like every lost reference (`FeatureError::Reference`).
- A place on a ring Edge is measured from the start of the range of the Edge, q = 0 at that start. It is as stable as the frame of the Curve of that Edge (the circle of a sketch keeps it), and it is the only origin a ring has.
- The Faces of the band keep today's names (`Blend` after the Edge, `Corner` after the Vertex, `End` after the Edge and the Vertex).
- The pieces of one Edge split at a control place carry the same name. The namer tells them apart as it does every group of Faces of one name (`LinkKind::Twin`).

**Regeneration.**

- A control place on a picked Edge keeps its fraction when the Edge changes length.
- A Vertex control keeps its value as long as the Vertex resolves.
- Edges that propagation adds lie beyond the outermost control places unless the user put a control place on them.

**Parameters.** `FeatureParameter::ControlSize(set, control)` and `ControlRho(set, control)` are the values of a control, and `ControlFraction(set, control)` its fraction. The drag handle of the size at a control place has the geometry of today's `Radius(set)` handle (`Size(set)` after the renaming) at that place. By [variables.md](variables.md) each of them can follow an expression: `Feature::parameters` lists the radius of a control as a length and its rho (on a conic only) and its fraction as percent, each where the control has it, and a driven value goes the way a typed one goes: the kind decides whether it is a value, and the checks of step 1 at regeneration whether the fillet can take it. Built so.

## Algorithm

### Steps

1. **Feature: values.**
   - The set's size is > 0, as today (`LengthNotPositive`).
   - Each control has at least one value (`ControlWithoutValue`).
   - A size value is ≥ 0 (`LengthNegative`), a rho lies in (0, 1) (`ConicShapeOutOfRange`), a fraction lies in (0, 1) (`ControlFractionOutOfRange`).
   - No two controls of a set name the same place (`ControlsCoincide`).
2. **Feature: references.**
   - The targets resolve as today (`resolve_target`).
   - A Vertex control resolves to a `VertexId`.
   - An `Along` control resolves to the path of Edges its reference became, ordered from `from`, and to the `VertexId` of `from`.
   - The feature hands each Edge to the operation as today's `BlendChainSpec`, with the section of the set's values and the courses of the set (`SectionCourses`, below).
3. **Phase A: runs.** The Edges are checked, grown along propagation and linked as today, with the largest size of the spec as the lever of every decision (`Chosen::radius`, as today) and without the test of the minimum size, which needs the value of a place. The paths of linked Edges, through the pieces of an Edge that phase A split, are the runs; the specs of one section and one set of courses (the Edges of one set) share them.
4. **Phase A: courses.** Per run and value:
   - The arc length of every Edge of the run (`Curve::length`; an Edge without one fails with `CourseWithoutLength`).
   - The control places of the spec that lie on the run are mapped to their arc length along it (`Run::place_of`; an inner place by `Curve::at_length_share`).
   - Places not certainly farther than the minimum size from each other or from a Vertex are one place, or fail with `ControlsCoincide`.
   - A control of the spec on no run fails with `ControlOffRun`.
5. **Phase A: splits.** Every control place inside an Edge splits it (`split_at`, as at a place where the blend runs out). The pieces are Edges of the run.
6. **Phase A: pieces.** Per Edge of the run:
   - Its section is the course over it (`Run::section_of`): every law one polynomial over the fraction of the arc length of the Edge from its start, turned round for an Edge that runs against the run.
   - A control value that is neither 0 as given nor certainly above the minimum size fails with `TooSmall`.
   - `check` asks the opening with the largest size of the piece as its lever, and the side test (`side_at`) with the ball of the sample's place. Places where the blend runs out are found and split as today.
   - **An apex is given, not found.** At an end where the course is 0 the piece runs out in the point of the control place. The samples whose band is not certainly wider than the tolerance of the Edge lie between the last sample that is and the apex; they keep the side of that sample, and no place is searched there.
7. **Phase A: chains.** The run is cut into chains where the band has no common cross section: at a run-out and an apex (a run-out is no joint), and at a Vertex where the balls do not meet (`meet_at_the_cross_section`, with the radius at the Vertex). An Edge on which no blend can be built ends the chains beside it.
8. **Phase B: the blend of an Edge.** `blend_of_edge` and every other reader of the section of an Edge take the section of that Edge (step 6) instead of the section of the whole chain. This fixes "Found in the kernel" 1.
9. **Phase B: ends, mitres, corners.**
   - Where today a construction takes `constant_size()` or `constant_offsets()` of the chain, it takes the section of the piece at its place: the cap points (`cap_points`), the standing corner, the ways of the rounds between.
   - P, X and Y are solved with the place as an unknown where the piece varies there (Principle 5), and by today's functions where it is constant. Stage 1 builds the cap and the mitre of a varying piece on its Surface continued beyond the end with the course continued (`Chain::section_over`), whose cross section at each place is the ball of that place; the solves with the place as an unknown are not built.
   - The sphere corner asks each piece at the Vertex for its constant size.
10. **Phase B: the surface.** A piece with a constant course folds as today. A varying one builds the procedural `BlendSurface`, whose cross section is the frozen arc (Principle 3).
11. **Phase C** is unchanged, except that the smooth flag of the Edge of a cross section between two pieces is measured (Principle 6).

### Stages

1. **Positive courses:** steps 1 to 11 for control values above the minimum size. This opens the old files. Built, with a course of the radius on a circular or conic section and of the rho on a conic (a conic whose radius varies is the procedural surface of the conic, one whose rho varies fails with `Unsupported.Surface`, as the table says); the second round of the blend does not propagate from an Edge whose own section varies.
2. **The apex:** the value 0, which needs an end of the blend surface where the circle has the radius 0 (`RunOutEnd::Apex`, a pole of the Surface). Until it is built, a control value of 0 fails with `Unsupported.RunOut`.
3. **A course at a tangent run-out** (case 17).

### New and changed functions, by crate

| Crate | Function or type | What |
|---|---|---|
| pm-geometry | `Law::Linear` | changed invariant: exactly two samples, the line through them, continued beyond them. An inner sample is a kink, which no blend surface holds (Principle 4); all users today pass two |
| pm-geometry | `Law::Smooth(Sample, Sample)` | new: v₀ + (v₁ − v₀)·(3t² − 2t³) over the share t between the two samples, continued beyond them as the same cubic |
| pm-geometry | `Law::restricted(f0, f1)` | changed precondition: f0 ≠ f1; f0 > f1 is the part read against its whole, for an Edge that runs against its run |
| pm-geometry | `Law::second_derivative` | new; `Build::radius` takes r″ from it instead of assuming 0 |
| pm-geometry | `Law::is_constant`, `min`, `max` of a `Part` | changed: over the part, not over the whole (a part of a line between equal values aside, a part is constant only if its whole is) |
| pm-geometry | `BlendSection::at(fraction)` | new: the section with every course constant at its value at a fraction, e.g. the ball at a Vertex of the piece |
| pm-geometry | `BlendSection::Conic { radius: Law, rho: Law }`, or `BallCurve::Conic { rho: Law }` after the refactor of [fillet-profiles.md](fillet-profiles.md) | changed: rho becomes a course |
| pm-geometry | `BlendSurface`, `BlendDefinition` | changed definition for a varying radius: the centre M of the fit is the centre of the ball, the radius vectors X and Y have the length r and span the plane of the centre and the contacts, X toward the Edge. For a constant radius these are today's data |
| pm-geometry | `RunOutEnd::Apex` | new (stage 2): the end where the radius is 0; the Surface names a pole there (`SingularityKind::Pole`) |
| pm-geometric-algorithms | `Build::circle_of`, `Build::circle_rate` | changed: the frozen circle and its derivative by u, from the ball, its contacts and their rates; the offset of the circle's centre along the motion of the ball (r·r′ over the speed of the centre) and the plane across that motion are dropped |
| pm-geometric-algorithms | `Build::radius` | changed: r, r′, r″ from the law, `Smooth` included |
| pm-geometric-algorithms | `LiftedCurve::first_reaching` and `MeetingPoint::at_distances` with the radius of the place | extended: the lift or the distance is the value of a course at the place of the centre, one more unknown and one more equation; a constant course is today's call |
| pm-operations | `SectionCourses { size: Vec<Control>, rho: Vec<Control>, transition }` in `BlendChainSpec`, `Control { place: ControlPlace, value: f64 }`, `ControlPlace::{Vertex(VertexId), Along { path: Vec<EdgeId>, from: Option<VertexId>, fraction: f64 }}` | new: the courses in topological places, built by the feature; empty is constant |
| pm-operations | `Run` with `Run::place_of`, `Run::section_of` | new: the run of phase A, a control place as arc length along it, the section of one of its Edges |
| pm-operations | `Chain::section_of` | removed: it restricts the course of a chain by the fractions of its Edges; `Run::section_of` replaces it, with the direction of the Edge and without a fallback for a length that fails |
| pm-operations | `Chain::section_along`, `blend_of_edge`, `cap_points`, `standing_corner`, the ways of the rounds between | changed: the section of the piece (steps 8 and 9) |
| pm-operations | `RunOut::Apex` | new (stage 2) |
| pm-operations | `BlendError::ControlOffRun { control }`, `ControlsCoincide { controls }`, `CourseWithoutLength(EdgeId)` | new |
| pm-features | `FilletSet::controls`, `FilletControl`, `ControlPlace`, `Transition`, `DEFAULT_CONTROL_FRACTION`; `FeatureParameter::ControlSize`, `ControlRho`, `ControlFraction` | new (feature definition) |
| pm-features | `ParameterError::ControlWithoutValue`, `ControlFractionOutOfRange`, `ControlsCoincide`, `LengthNegative` | new |
| pm-protocol, pm-api | `FilletSet`, `FeatureSpec::Fillet` | the same fields; files of version 1 left out empty `controls` and a straight `transition` |

Nothing new is needed in pm-numerics. No spline is solved: a transition is a closed form of two control values.

### Tolerances

| Quantity | Kind | Comparison | `Within` |
|---|---|---|---|
| a fraction q against 0 and 1; a rho against 0 and 1; a control value against 0 | numbers as the user gave them | `compare_exact`, with that reason | – (exact) |
| two control values of one course, for "constant" | numbers as the user gave them | `compare_exact` ("control values as given, which a constant course repeats exactly"), as `Law::is_constant` today | – |
| the distance along the run between two control places, or between a control place and a Vertex, against the minimum size | length | `compare_with_tolerance(d, MIN_FEATURE_FACTOR · tol, tol)` with the largest tolerance of the Edge and its Vertices | one place: merged if the values are equal as given, else `ControlsCoincide` |
| a control value against the minimum size | length | the same comparison | `TooSmall`: a clean failure |
| the band of a sample against the tolerance of the Edge (the side of the ball) | length | as today (`opening`, `clearances`) | not open; next to an apex the side of the last open sample (step 6) |
| the Edge between two pieces | angle times lever | `joins_smoothly_along`, as for every new Edge | smooth |

### Representation of the surfaces

- **A constant piece** folds where today's blend folds: cylinder, torus, sphere, and extrusion or sweep of the conic.
- **A varying piece** is the procedural `BlendSurface`. Per station it holds the ball's centre, the two radius vectors, and the parameters of the contacts (today's 13 coordinates), fitted as today in quintic pieces along u. Across, the circle is exact.
- **A varying conic** is the conic through the contacts with the rho of the place. Where only its radius varies, the procedural surface carries it as the profile of the conic in the frame of its contact points and apex ([fillet-profiles.md](fillet-profiles.md), stage 4); where its rho varies, its shape in that frame changes along u, it has no profile and fails with `Unsupported.Surface`.
- **A straight course on two planes along a straight Edge** (the old domain) has every section in the plane across the Edge, with a linear radius and a centre that moves on a line: every section is the first one scaled about the point where the radius is 0. That Surface is a rational NURBS of degree 2 across and 1 along, exactly. It is not built as a fold: the design notes measured that the cut of a plane with a cone that is not a circle costs as much as the cut with the fitted blend (0.6 to 0.9 ms), so a closed form of the Surface alone gains nothing in phase C. It is the special case to add when a measurement of the operation shows a gain, tested against the procedural surface.

## Contracts

- **`Law::Smooth`.**
  - Invariant: two samples with `at` in [0, 1], the first strictly before the second (exactly, as `Linear`). Established by the constructor `Law::smooth`, which asserts it.
  - Postcondition: it takes the values of its samples at them, has slope zero there, is monotone between them, and is the same cubic beyond them.
- **`Law::restricted(f0, f1)`.** Postcondition: `restricted(f0, f1).at(f) == at(f0 + f·(f1 − f0))` for every f, also beyond [0, 1] and for f0 > f1.
- **`BlendSection::at(f)`.** Postcondition: a section whose courses are constant, with the values at f.
- **`BlendSurface` with a varying radius.**
  - Invariant: at every station the centre of the fit is at the distance r from both supports within the corrector target, and both contacts lie on the circle.
  - Postcondition: for a constant radius the Surface is today's, bit for bit.
- **`SectionCourses`** (operations).
  - Invariant: per value no two controls at the same place; every value in its range; the feature establishes both.
  - Precondition of `Run::place_of`: every `Along::path` is a path of Edges in order from `from`. Violated is a bug of the feature.
- **`Run::section_of(world, edge)`.**
  - Precondition: `edge` belongs to the run, and no control place lies inside it (step 5).
  - Postcondition: the section over the Edge's own fraction from its start to its end; two Edges of a run that share a Vertex give the same values there, exactly (the value of the course at that place, computed once).
- **The variable fillet.**
  - Postcondition: the band is G1 to its supports. At each place its cross section is that of the constant fillet with the values there, within the fit tolerance. It is split exactly at the Vertices of the run, at the changes of support and at the control places.
  - Errors: those of today's fillet, plus the parameter errors of step 1 and the `BlendError`s above.

## Costs

| Item | Constant fillet | Variable fillet |
|---|---|---|
| course per run | none | one arc length per Edge (one quadrature each), one closed form per control place; no solve |
| value at a station | O(1) | O(1): the piece has one polynomial; no allocation |
| section per station | the circle of the ball | the same circle; r′ and r″ from the law for the fit's data |
| surface | folded on planes, cylinders and coaxial surfaces of revolution: 0.1 to 20 ms per fillet (the measurements of the fillet) | procedural: the march and the fit, and phase C intersects a fitted surface: as for a procedural blend today, 100 ms to 1.9 s per fillet on curved supports. the design notes measured the operation on the edge of a cube with a linear law at about 4 ms against 0.2 ms for the constant radius |
| P, X, Y | closed forms and Newton on three or four unknowns | one unknown more where the piece varies there |
| splits | none | one Vertex and one Face more per control place inside an Edge; one cross section per joint |
| memory per run | one value | two numbers per control place |

The variable fillet of an old file (one straight Edge between planes) is therefore about 20 times slower than the constant fillet of the same Edge.

## UI

`app/packages/ui/src/features/fillet-feature.tsx`:

- **Fillet type** (`fillet.kind`): "Constant", "Variable", "Full round". "Variable" shows the controls of each set and the transition. It does not change the definition, since a set without controls is constant. "Full round" switches to the Faces of [fillet-full-round.md](fillet-full-round.md). Not offered until the full round is built.
- **Per set, in "Variable":**
  - the targets box and the size field as today, the field labelled as the value where no control gives one;
  - a list of control places with a row per place: its label, a size field (radius or chord width), and for a conic a rho field. An empty field means the course has no control there, and its placeholder shows the value the course takes there.
  - The kernel lists the Vertices of the set's runs (with propagated Edges) and the user's inner places.
  - "Add point" picks an Edge of the set and adds a place at `DEFAULT_CONTROL_FRACTION` from its first Vertex. Its row has a percent field and a "from" switch between the two Vertices of the Edge. Built as a selection box of the set's control places: a picked Vertex adds a control there, a picked Edge one inside it; the UI sends no `from`, and the session fills in the start Vertex of the Edge. The "from" switch is not built.
  - "Remove" deletes a control. Built: the expressions of its numbers go with it, and those of the later controls of the set move down with their numbers.
  - Built: the radius, rho and percent fields of a control take expressions (`FeatureModule.numbers` lists them where the control has them). An empty field is an absent number: an expression typed there is kept once its value made the number present.
  - The percent field takes what the kernel accepts on some Edge, from 0 % up to below 100 % (`shareBelowWhole`): 0 % is a place inside a ring Edge, the start of its range (case 31), and on an Edge with a Vertex the kernel refuses it (`error.Parameter.ControlFractionOutOfRange`), which the page shows. The page does not decide which Edge is a ring.
- **Transition**: a choice "Straight" or "Smooth".
- **Preview.**
  - Markers at every control place, with the value at the place, like the instance markers of a pattern. A click selects the row; a marker of an inner place can be dragged along its Edge, and the kernel answers with the new fraction. Built: a knob at each control and a ring at each Vertex without one, a click on which adds a control there with the value the course takes; dragging is not built.
  - Size drag handles at the control places that have a value: the parameter marks of `ControlSize`.
  - The kernel reports the places in `Previewed`: a new field `fillet: Option<FilletPreviewView>` with `controls: Vec<ControlMarkerView { set, control: Option<usize>, position, vertex: Option<NameId>, value }>`. `control` is none for a Vertex without a value; `vertex` is the Vertex at the place, none inside an Edge, so that the page can add a control there.
- **Hint**: under the list, `fillet.variableHint`.

The UI computes no position and no value: the places, their positions and the values at places without control all come from the kernel.

**i18n keys**, each in `en.ts` and `de.ts`:

- **Labels:** `fillet.kind`, `fillet.kind.constant`, `fillet.kind.variable`, `fillet.kind.fullRound`, `fillet.controls`, `fillet.control.vertex` (with `{n}`), `fillet.control.along` (with `{n}`), `fillet.control.fraction`, `fillet.control.from`, `fillet.control.rho`, `fillet.addControl`, `fillet.removeControl`, `fillet.transition`, `fillet.transition.straight`, `fillet.transition.smooth`, `fillet.variableHint`. The size field of a row takes the label of the set's size field, `fillet.radius` or `fillet.chordWidth` ([fillet-profiles.md](fillet-profiles.md)). `fillet.kind.fullRound` and `fillet.addControl` come with the full round and the "from" switch; the numbers of a control in the varied numbers of a pattern take `parameter.controlSize`, `parameter.controlRho` and `parameter.controlFraction`.
- **Errors:** `error.Parameter.ControlWithoutValue`, `error.Parameter.ControlFractionOutOfRange`, `error.Parameter.ControlsCoincide`, `error.Parameter.LengthNegative`, `error.Operation.Blend.ControlOffRun`, `error.Operation.Blend.ControlsCoincide`, `error.Operation.Blend.CourseWithoutLength`.

## Translation of old files

In `kernel/crates/fwpart/src/solids.rs` (`Builder::fillet`), `filletType: "variable"`:

| Old field | New |
|---|---|
| `edges` | exactly one entry `{faces, at}`; it must resolve to one new Edge (as the old required one hit), else `TranslationError::Unsupported` |
| `radii: [r0, r1]` | two numbers, else `TranslationError::Syntax`; `r0` is the value at the start Vertex, `r1` at the end Vertex, as two `ControlPlace::Vertex` controls; `FilletSet::size` = `r0` (not read: the run has controls). A value not above 0 made the old feature fail; such a file carries that failure in `located.after` and is treated as every failed old feature |
| the start Vertex | the end of the old Edge nearer the pick `edges[0].at`; on a tie the start of the old Edge's Curve. The translator needs the two ends of the old law from `located` (below). Without them it compares the pick point with the two Vertices of the new Edge: the nearer is the start, and two distances that do not differ by more than `AT_REACH` are a `TranslationError::Query` |
| `profile` | `circular`, `conic`, `chord`, `curvature` ([fillet-profiles.md](fillet-profiles.md)); default circular. All four fillets of the corpus are circular |
| `rhos: [a, b]` (conic) | rho values of the same two controls; absent: the constant rho `rho` (default 0.5) |
| `chord` profile | the two values are widths: a width course ([fillet-profiles.md](fillet-profiles.md)). The old converted them to radii once, with the angle at the middle of the Edge, so the results agree where the angle along the Edge is constant |
| `curvature` profile | a radius course with `shape` (default 0.5) and `g3` (default false) constant; the old multiplied both radii by the spring ratio, which the section does here ([fillet-profiles.md](fillet-profiles.md)) |
| `curvature` profile with `rhos` | cannot occur: `rhos` is read only with the conic profile |
| `propagate` | honoured; default true, false only if the file says false. The translator ignores `propagate: false` today for every fillet ("Found in the kernel" 8) |
| `radius` | ignored: the UI's value of the constant type |
| `num` | as for every feature |
| transition | `Straight` |

With equal radii the controls carry equal values: a constant course (case 2), as the old built the constant fillet.

**From `located`.**

- `OldEdge::at` gives the located middle of the Edge where `located` is present, so for the start Vertex the translator reads the pick point `edges[0].at` itself.
- The locator of the earlier code base must also write the two end points of the old law, as `located.law: { start: [x, y, z], end: [x, y, z] }`: the points `a` and `b` of `fw_ops::blend::Varying`.
- The translator maps each to the Vertex of the new Edge within `AT_REACH` times the diagonal of the part (`locate::reach`), the reach every other located point of the translator has. A point that hits neither Vertex is a `TranslationError::Query`.
- The locator of the earlier code base does not write `located.law` yet, and the corpus files have no `located` block: the translator takes the start Vertex from the pick, and the tests write small old parts with and without `located.law`.

**Expected difference.** Where the cap of an end lies beyond the end of the Edge, the old held the end value there and broke its surface at the end section; here the last piece is continued (case 16). The bodies differ there by less than the band is wide times the square of the rate.

## Tests

### Unit tests

- **`Law::Smooth`:**
  - it takes its sample values, with slope zero there; monotone between them (against dense sampling);
  - `second_derivative` against differences;
  - `restricted`, also read against the whole and beyond [0, 1];
  - the special case: equal sample values give the constant, equal to `Law::Constant` at every fraction.
- **`Law::Linear`:** two samples; a part of it; `is_constant`, `min` and `max` of a part over the part.
- **`BlendSection::at`**, for every kind of section.
- **`BlendSurface` with a varying law:**
  - at every station the centre is at the distance r from both supports and the section is the great circle through the contacts;
  - on two planes along a straight Edge with a linear law, every section lies in the plane across the Edge, and the Surface lies on the cone over its first section about the point where r is 0 (closed form) within the fit tolerance;
  - on a plane and a cylinder (the rim of a boss) with a linear law: the band is tangent to both supports along its contact curves;
  - the special case: with a constant law the Surface is today's, compared bit for bit.
- **`Run::place_of`, `Run::section_of`:**
  - places mapped to arc lengths, also for an Edge against the run, a referenced Edge split into two, and a ring Edge;
  - held beyond the outermost place on propagated Edges;
  - two Edges of a run give the same value at their common Vertex, exactly;
  - one place for two places within the minimum size, and `ControlsCoincide` with different values;
  - `ControlOffRun`; `CourseWithoutLength`.
- **Splits:** a control place inside an Edge splits it, whatever the values; two constant pieces of one value merge to one Face.
- **P, X, Y with the place as an unknown** against the constant case, and on a linear course between planes against the closed form.
- **Apex** (stage 2): the value 0 at a Vertex and at an inner place; no place is searched beside it.
- **Feature:** the parameter errors of step 1.

### Part tests

Each part test also runs its constant counterpart as the special case where one exists.

1. **One Edge of a block of length L, r from r₀ to r₁, straight.**
   - Volume: the sections lie in the planes across the Edge, each with the area (1 − π/4)·r², so the removed volume is (1 − π/4)·L·(r₀² + r₀·r₁ + r₁²)/3.
   - Counts: one Face.
   - The variant with all values equal is the constant fillet of that value.
2. **As 1, smooth.** Volume (1 − π/4)·L·(r₀² + r₀·Δ + 13·Δ²/35) with Δ = r₁ − r₀ (the integral of the square of the cubic).
3. **As 1 with a control inside the Edge, straight.** Two Faces; the Edge between them creased where the slopes differ and smooth where the three values lie on one line.
4. **As 3, smooth.** Two Faces; the Edge between them smooth.
5. **The top chain of a D-shaped block** (line, arc, line), values only at the two ends. One Face per Edge; the crease at the joints of line and arc measured against the order of Principle 6. With a value at each joint and the smooth transition: every Edge between the Faces smooth.
6. **An Edge whose end Face is oblique, straight course.** One Face up to the cap; the radius at the cap point is the one of its place (case 16).
7. **Two Edges of a block at a convex corner,** one set, different values at the corner: the mitre with each ball at its place.
8. **Three Edges of a block at a corner, a course on one of them:** `Unsupported.Vertex` (case 20); all three constant near the corner: the sphere.
9. **r = 0 at one Vertex** (stage 2): a three-sided Face that ends in the point; volume (1 − π/4)·L·r₁²/3.
10. **The 4 variable fillets of the old corpus.** Counts and volume against the old results.

## Found in the kernel

Verified against the code before stage 1; 1 to 3 were harmless only while every course was constant. What stage 1 made of each:

- **1** fixed: every Edge of a chain carries its own section (`Chain::sections`, from `Run::section_of`), and `blend_of_edge` and every other reader take it, restricted to the part of the Edge they blend (`Chain::section_over`).
- **2** fixed: `Chain::section_of` is removed; a length that does not converge fails with `CourseWithoutLength`.
- **3** fixed: `Law::Linear` holds exactly two samples, and its documentation says so.
- **4** fixed: `is_constant`, `min` and `max` of a part answer over the part.
- **5** fixed: `Build::radius` takes r″ from `Law::second_derivative`.
- **6** fixed: the minimum size is asked of the value at each place, not of the smallest size of the whole section.
- **7** in part: the sphere corner and the standing ball ask the section of each piece at the Vertex, so they hold where the pieces there are constant; where a course varies at a corner of three blends, `Unsupported.Vertex` (case 20). A construction of one ball for the whole chain (`Chain::constant_section`, e.g. a ball that stands still on earlier rounds) is not offered to a varying chain.
- **8** fixed: the translator honours `propagate: false` for every fillet.

The findings as they were:

1. **`blend_of_edge` passes the section of the whole chain.** It passes `chain.section_along(edge)` to `edge_blend` (`kernel/crates/operations/src/blend/trace.rs`, line 326), and `Build::radius` reads a law over the fraction of the arc length of that one Edge (`kernel/crates/geometric-algorithms/src/blend_build/system.rs`, line 128). So each Edge of a chain would run the whole course over its own length. `Chain::section_of`, which restricts the course to the Edge's share (`kernel/crates/operations/src/blend/definition.rs`, line 119), is used only for the blend kind stored on the Face (`trace.rs`, lines 10111 and 12094), and it does not turn the course round for an Edge that runs against the chain. The other readers of `section_along` (`trace.rs` lines 3823, 4948, 5170, 5588, 5908; `cap.rs` lines 3044, 3086, 3146) take the whole chain's course too.
2. **`Chain::section_of` falls back silently.** It measures an Edge whose length fails by its parameter range (`unwrap_or(x.t1() - x.t0())`, `definition.rs`, line 128), and the fractions are then wrong for a Curve not parametrised by arc length.
3. **`Law::Linear` admits inner samples that no blend surface holds, and its documentation says otherwise.** The doc comment of `Law` says the surface of a piecewise linear course "is only G1 across the cross sections" at an inner sample (`kernel/crates/geometry/src/blend.rs`, lines 80 and 81). With the envelope the cross section jumps there, and the measured result is `NoSection` (the design notes).
4. **`Law::is_constant`, `min` and `max` of a `Law::Part` answer for the whole course** (`blend.rs`, lines 181, 209 and 224): a part over a stretch where the whole is constant does not fold, and its bounds are those of the whole.
5. **`Build::radius` assumes a second derivative of 0** ("every course is piecewise linear", `system.rs`, lines 124 to 158).
6. **Phase A raises `TooSmall` from the smallest size of the whole section** (`definition.rs`, line 298 and lines 466 to 470), so a course that reaches 0 at a Vertex would be rejected.
7. **Constructions that require a constant section** return `None` or `Unsupported` for a varying one: `trace.rs` at lines 2463, 2850, 2958, 3002, 3834, 3864 and 4948, `cap.rs` at line 269, and `reblend.rs` at lines 73 and 199.
8. **The translator ignores `propagate: false`.** It always propagates (`FilletFeature::new(name, vec![set], true)`, `kernel/crates/fwpart/src/solids.rs`, line 516); the old default is true, and false only where the file says so.

Not defects, but what the design replaces: the procedural `BlendSurface` builds the envelope for a varying law (`Build::circle_of` and `Build::circle_rate` in `blend_build/section.rs`, the module documentation of `blend_surface.rs`), and the fixtures with a growing `Law::linear` (`growing()` in `blend_build/tests.rs` and in `geometry/src/test_support/blend_fixtures.rs`, read at some 30 places of the tests) are that envelope. A conic's rho is a number (`BlendSection::Conic { rho: f64 }`, `blend.rs`, line 275).

## Open points

None. Decided at the sign-off:

1. **The frozen section, not the envelope** (Principle 3). It replaces a definition the kernel has built and tested. The frozen section is closed at every joint and every control place, is what the old files built, gives a circular arc of the given radius at every control place, and is tangent to both supports along its rails, since at each place it is the arc of a ball that touches them there. The envelope is the true rolling ball and gives the exact cone on planes, but it has a gap wherever the rate of the radius by the motion of the centre jumps: at every control place of a straight course, at every joint of a line and an arc with a course that is not stationary, at every change of support onto another curvature. Closing those gaps needs a lune of the ball at each of them, a two-sided sliver Face.
2. **A Vertex without a value is interpolated or held** (Principle 2). With a default per Vertex, a course over a tangent run would fall back to the set's value at every inner Vertex.
3. **The page offers as courses the radius or the width and, for a conic, rho,** as the old application does. The rule takes the offsets of a chamfer as courses unchanged; the page adds them when a user needs them. The lengths of a chamfer measured from its Edge, and its angle, are constant ([chamfer-lengths.md](chamfer-lengths.md)). The shape of a curvature-continuous section stays constant: a course of it would change the ball as well ([fillet-profiles.md](fillet-profiles.md)).
4. **The apex, a radius of 0, is stage 2,** after the positive course, since it needs a new end of the blend surface. No old file has one (the old refused it).
5. **Corners of three blends with a course fail until the corner patch exists** (the rule of a blend at a Vertex); no old file needs them, and the design of the corner patch takes the varying ball.

## Rejected

- **The envelope of the balls**, today's definition of `BlendSurface` for a varying law. See open point 1. Besides the gaps: where the course is held beyond a control place, the last section of the varying piece (r′ ≠ 0) differs from the first section of the held piece (r′ = 0), and the old files differ from it by the order 0.09·r·r′².
- **A C2 cubic spline through all control places of the run** as the smooth transition. It is not local (one value moves the whole course), it overshoots its control values (a radius below 0, a rho outside its range, which would be an error the user cannot foresee), and it is stationary only at its ends, so it creases at every inner Vertex with a jump of curvature even where the user gave a value. It needs no new code either way (`Nurbs::interpolating` with clamped ends or closed), but between two control places it is the same cubic as Principle 2, and with more it has no advantage a Face of the band could show, since the band is split at every control place (Principle 4).
- **A course that is held beyond an end of the run** where the band is continued to its cap. The cap would see a constant ball beyond the end, but a cap point may as well lie before the end, where the radius varies, so the solve with the place as an unknown is needed anyway; and the held continuation breaks the Surface at the end section, which makes a piece and a creased Edge of their own beside an oblique end Face.
- **A split only where a straight course kinks** (the middle value off the line of its neighbours, against a tolerance). The Faces of the band and their names would change at one value of a dragged control.
- **A course over the fraction of the arc length of the chain as the definition** (today's `Law` alone). An earlier feature that changes the length of one Edge of the run would move every place. Topological places stay where the user put them, and the laws are built from them per regeneration.
- **Every Vertex of the set as a control place, with the set's value where none is given.** See open point 2.

## Links to add

- [README.md](../README.md): the fillet in the feature list, variable radius, with a link here.
- [conic-fillet.md](conic-fillet.md), "Open": rho as a course.
- the rules of Vertex, Edge and Face, the blend sections: "the ball at its place" for a course; in the tables "Edges" and "Stretches", that the Edge of a cross section between two pieces is smooth where measured so.
- the rule of the joints of a blend: a control place is a joint; in "The band of a blend that folds over the part it keeps", that its principle speaks of constant pieces.
- the rule of the run-out of a blend: an apex is a place where both contact curves meet the Edge, given by the course.
