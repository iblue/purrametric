# Surface Sketch: possible problems to solve during development

**Status:** signed off by the user (2026-12-04), together with [surface-sketch.md](surface-sketch.md). Found in a review of that plan after its sign-off. All solved during development (2026-12-04 to 2026-12-05): each problem below says which section of surface-sketch.md now holds its rule, and the History there records the decisions and the alternatives.

This document lists the problems that a review found in the plan of the Surface Sketch ([surface-sketch.md](surface-sketch.md)) after it was signed off. None of them changes the principle of the plan: each leaves a rule open, makes a rule depend on something arbitrary, or contradicts another document.

## Goal

**Whoever builds the Surface Sketch solves every problem below during development, in the step of the order of the work that the problem names, before that step is finished.** The user's sign-off of this document delegates these solutions to the maintainer: they need no sign-off of their own.

## Principle

- **A rule, not a case.** A problem is solved by a rule that follows from the principle of surface-sketch.md and explains the cases that plan already has. Where a solution would be one more case distinction or a threshold justified by a single part, the project's rule "No further special rule" (CLAUDE.md) applies: stop and report.
- **The direction is a suggestion.** The direction given at each problem is what the review suggests. The maintainer decides while building and measuring, and may solve a problem differently.
- **The plan first, then the code.** The solution is written into surface-sketch.md where its rule belongs (the section, its table of cases, the errors), and the decision with the alternatives considered into the History there, before the code for it. The problem is then marked solved here, naming the section that now holds the rule.
- **Decisions of the user.** Where a problem touches a decision the user made, it says so. The maintainer keeps or changes that decision by the same principle and records why.

## Overview

| | Problem | Step | Solved in surface-sketch.md |
|---|---|---|---|
| P1 | Where an image crosses an Edge | 1 and 2 | sections 1, 2 and 9 |
| P2 | The cut of turns about a point depends on the seam | 1 and 3 | sections 4, 9 and 13 |
| P3 | Which Faces are developable | 1 | section 2 |
| P4 | Carrying places by (u, v) needs stable parameterizations | 2 | section 6 |
| P5 | The Transform of a Surface Sketch | 2 | section 12 and Errors; [transform.md](transform.md), section 7 |
| P6 | The test of holes and bands is not needed before step 8 | 1 | section 4 |
| P7 | Unwrap and Wrap morph instead of unrolling | 4 | section 13 |
| P8 | The rule of holes strains a band of a sphere | 8 | section 4 |
| P9 | The metric of the sketch jumps at the boundary of strained Faces | 8 | section 5 |
| P10 | The origin at a pole has no x direction | 8 | section 2 |
| P11 | The residuals and the energy of the least strain | 8 | Implementation ideas |
| P12 | Angles on strained Faces are not shown as changed | 8 | sections 5 and 13 |

## Steps 1 and 2: developable Faces and the sketch in the kernel

### P1. Where an image crosses an Edge

**Problem.** Section 1 says that each piece of an image lies exactly on its Surface, however accurately Φ is computed. That is true per piece, but the pieces form a chain only where Φ_f and Φ_g agree on the Edge they share.

- It holds exactly for the closed forms, whose smooth joins run along rulings.
- It holds only within the accuracy for computed developments (step 1) and for the least strain (step 8). The implementation idea even makes the joins least-squares residuals, and a B-spline over a trimmed box cannot match a rigid development along an arbitrary PCurve exactly.
- The boundary has the same problem. Section 9 cuts curves at the fixed boundary curves in the flat, and on a cone these are fits (an oblique plane cut of a cone, for example). The end of a piece then lies off the Edge by the error of the fit, but the regions and Split Line (sections 11 and 12) need it on the Edge.

**Direction.** A crossing of an Edge, whether a join or the boundary, is decided once, as a point on the Edge, and every piece that meets there ends at that point. "What the method must deliver" (section 2) gets a bound on the mismatch of Φ across a join, measured on the Faces: the linear resolution.

**Solved when** sections 1, 2 and 9 state the rule, and tests show that a curve across a computed join and a curve across a fitted boundary on a cone end on the Edge within the linear resolution on both sides.

**Solved** (2026-12-04): a crossing of an Edge is decided once, as a point on the Edge, and both pieces end there (section 1); the two sides of a join meet within the sum of their tolerances (section 2, What the method must deliver); section 9 cuts at the boundary by the same rule. Tested: a curve across a computed join (an extrusion beside a plane) and a curve across a fitted boundary on a cone end on the Edge within the linear resolution on both sides; a curve across a plane, a fillet and a plane is a chain of three exact pieces meeting on the joins.

### P2. The cut of turns about a point depends on the seam

**Problem.** The flat reaches half a turn to each side of the middle of the main turn (section 4), and the main turn is cut at the seam. For a single cone Face, the cut ray therefore lies on the generator opposite the seam, which the parameterization of the Surface picks arbitrarily. Section 4 says that the main turn and its cut are only how the flat is drawn. That is true for turns side by side, but false for turns about a point, where the cut decides which pieces of an entity have an image (section 9). A seam moved upstream changes images.

The terms are ambiguous as well:

- "turn" means both a copy of the Faces and a revolution of 2π about c;
- "cut" means the cut of the main turn at the seam, the ray beyond the reach, and the cut of a curve where it meets its copy (sections 7 and 14).

**Direction.** The reach is centred on the origin, a place the user chose and section 6 carries: the cut ray lies half a revolution from the origin. One of the meanings of each term is renamed.

**Solved when** sections 4, 9 and 13 state the reach from the origin, the terms have one meaning each, and a test shows that moving the seam of a cone upstream changes no image.

**Solved** (2026-12-05): the main turn is the flat of every Face once within half a turn of the origin by the turn coordinate, its ends straight lines or rays through the Faces, the reach half a revolution on either side of the origin, also for rings of Faces (section 4, with the user's decision in its History); sections 9 and 13 name the cut and the ends from the origin; section 4 gives the terms (a turn, a revolution, the ends, the cut, a split). Tested: moving the seam of a band, or the join where a ring of Faces closes, changes no point of the main turn; the meshes of a ring lie on the main turn once.

### P3. Which Faces are developable

**Problem.** The table of section 2 names the plane, the cylinder, the cone, the extrusion and the developable NURBS Surface. The kernel also has offset, straight, blend, sweep, loft and guided loft Surfaces, and any of them can be developable: an offset of a cylinder, a fillet of variable radius along a straight spine (a patch of a cone), a straight Surface beside a cylinder. The classification decides whether a Face is laid out rigidly or strained, and therefore whether `DevelopmentsDoNotFit` refuses the sketch. A nearly developable NURBS Face from an import would flip between refused and accepted with noise.

**Direction.** One rule for every kind of Surface, with a derived tolerance. For example: a Face is developable where a development exists whose change of lengths stays within the linear resolution over the size of the Face. The kinds with a closed form are its special cases and are tested against it.

**Solved when** section 2 states the rule, there are tests per kind of Surface, and there is a test with a NURBS Surface perturbed just below and just above the tolerance.

**Solved** (2026-12-04): a Face is developable where its development along u then v and along v then u agrees within the linear resolution at every node inside it (section 2). Tested per kind: the plane, the cylinder and the cone against their closed forms, an extrusion, a bent NURBS patch, a sphere, an offset, a straight Surface, a sweep with and without twist, a loft; a bump on a NURBS patch at half and at twice the tolerance. The blend and the guided loft are decided by the same function and have no test of their own.

### P4. Carrying places by (u, v) needs stable parameterizations

**Problem.** Section 6 keeps the values of the parameters, or their share of the range, across a change of the Faces. This was the user's decision (second review, 2026-12-04: follow the Faces by their (u, v)). It holds only where regenerating an upstream feature gives Surfaces whose u origin, u direction, v origin, orientation and knot range follow the geometry. No contract in the kernel says so: Surfaces are built from whatever frame their constructor is given. Where it fails, the free points of the sketch jump around the part when a radius changes, and the +x direction at the origin (section 2) turns with them.

**Direction.** Find out where the kernel keeps parameterizations stable, and make that a stated contract wherever the carrying relies on it. Test the changes that matter: the radius of an extruded circle, the radius of a fillet, a refitted NURBS Surface, a reversed Surface. Where stability cannot hold, (u, v) only chooses among candidates found by their position in space.

**Solved when** section 6 names the contract it relies on and the tests pass, or the rule of section 6 has changed.

**Solved** (2026-12-04): the rule stays; section 6 names its contract (the Surfaces of an extrusion keep the frame of their profile, a refitted NURBS Surface the share of its knots, a Surface is never reversed). Tested: a wider extruded circle keeps angle, height and turn of every point; a wider round keeps the share across and the place along it; a refitted NURBS Surface keeps the share of its knots; the wall of a pocket, a Face against its Surface, keeps angle and height when the pocket widens. No case needed the fallback by position in space.

### P5. The Transform of a Surface Sketch

**Problem.** Section 12 refuses a Transform of a Surface Sketch as a reference of the wrong kind. [transform.md](transform.md), section 7, accepts every sketch (`Need::One`, kind Sketch) and moves its frame (`Frame::transformed`), which does not place a Surface Sketch. `WrongKind` is the wrong error as well, since a Surface Sketch is a sketch.

**Direction.** One rule in both documents. A Surface Sketch lies on its Faces, and by the rule of transform.md, what an object lies on does not move with it, so a moved Surface Sketch would no longer lie on its Faces. The natural rule is a refusal with an error of its own, written into both documents.

**Solved when** both documents state the same rule and the error is in the table of errors of each.

**Solved** (2026-12-04): whatever would move a Surface Sketch off its Faces refuses it with `SketchOnFaces` naming the sketch (section 12 and Errors; transform.md, section 7 and its table of cases). Today that is the copies of a mirror and of a pattern; the Transform moves bodies only, and moving a sketch states as its precondition that the sketch lies in a frame.

### P6. The test of holes and bands is not needed before step 8

**Observation.** While every Face is developable (steps 1 to 7), R always comes from the developments, because every way around the Faces runs through developable Faces. On developable Faces, a way around that the plan calls a hole always gives R = identity. The topological test of section 4 (a boundary Loop on one Surface that closes beyond it) therefore decides nothing that R does not already decide.

**Direction.** Build step 1 on R alone. The rule "any number of holes together with at most one band" becomes "at most one independent way around whose R is not the identity", and an R that reflects is a sheet without two sides (`NoFlattening`). The topological test is reconsidered together with P8.

**Solved when** section 4 states the rule by R, or step 8 has decided otherwise with P8.

**Solved** (2026-12-05, with P8): section 4 decides holes and bands by R, with at most one way around that goes around, refused otherwise with `NoFlattening`; a reflecting ring is `NoFlattening` as well. The topological test of holes is gone.

## Step 4: the wrapped view

### P7. Unwrap and Wrap morph instead of unrolling

**Problem.** Section 13 moves every point linearly from its place on the Faces to its place in the flat and promises that the user sees a curve "unroll off the Faces". A linear interpolation is a morph, not an unrolling: halfway through, a whole cylinder passes through itself.

**Direction.** On developable Faces with a closed form, a true unrolling is available: the Faces bent through intermediate shapes that keep their lengths (a cylinder of growing radius). Elsewhere the interpolation stays linear. The UI may only interpolate what the kernel sends (CLAUDE.md: the UI computes no geometry), so either the kernel sends the intermediate shapes, or the UI's interpolation is defined in a way that is display, not geometry.

**Solved when** section 13 states what the animation shows on which Faces, and who computes it.

**Solved** (2026-12-04): the kernel computes every stage; Faces with a development in closed form bend through shapes that keep their lengths, the others move straight; the UI only chooses when to ask (section 13, Unwrap and Wrap, and What the UI computes).

## Step 8: Faces of double curvature

### P8. The rule of holes strains a band of a sphere

**Problem.** By section 4, a band of a sphere between two parallels is a hole (the sphere closes on either side), so it is laid out as one piece, an annulus. For a band of ±10° about the equator, the annulus needs about 15 to 20 % strain at its edges, whereas a strip with R near a translation needs about 1 %. On the annulus, a ring around the band also cannot be drawn as a line. The table's "strained like every Face of a sphere" understates this. The topological test also misses a hole whose rim crosses two Surfaces: a hole drilled through a fillet and the plate beside it is then a band.

The current rule follows the user's distinction from the second review (a hole was cut out of a Surface, a band is a hole by itself), and it has a real merit: a dome lays out the same with or without a small vent.

**Direction.** Either R always comes from the energy (or from the developable Faces), with a hole as the case R = identity, a rotation by 2π. A cone with its half angle towards 90° shows that both belong to one family. The layout to start from could then be decided by the turning of the boundary Loops of the way around. Or the rule stays, and section 4 states the strain it costs honestly. The maintainer decides by measuring both on spheres, tori, domes with vents and NURBS Faces with cut-outs.

**Solved when** section 4 states the rule with its cases, measured.

**Solved** (2026-12-05): R comes from the least strain unless a smooth pole closes the region (a cap), measured on bands of a sphere and domes with vents (section 4, with the measurements and the table of cases).

### P9. The metric of the sketch jumps at the boundary of strained Faces

**Problem.** Section 5 measures lengths in the metric of the Faces on them and in the flat's own metric beyond them. On a strained Face the two differ at the boundary by the strain there. A length stays continuous in the ends of its segment, as section 5 says, but it is not differentiable where an end crosses the boundary. Points snapped onto Edges and Vertices sit exactly there, and Gauss–Newton will oscillate. On developable Faces the metrics agree, so there is no jump.

**Direction.** A metric that is continuous across the boundary: the metric of the Faces extended beyond them, for example through the Surface beyond the Face where Φ_f is defined there, faded into the flat's own.

**Solved when** section 5 defines the metric beyond the Faces with its continuity, and a test solves a dimensioned segment whose ends lie on the boundary of a strained Face.

**Solved** (2026-12-05): beyond the Faces the metric of the Face a point is placed on, continued beyond it, fades into the flat's own over a band (section 5). Tested: a segment whose ends are held on the rim of a strained dome, its length dimensioned, solves, and its image on the dome has that length.

### P10. The origin at a pole has no x direction

**Problem.** Section 2 takes +x from the direction of S_u at the origin. At a pole S_u = 0, and the top of a dome is the natural place to open a sketch with a right click (section 13).

**Direction.** The x direction at a pole comes from the chart around it (section 2), for example the limit of S_u along a fixed u, and is carried with the origin like every place.

**Solved when** section 2 states the direction at a pole, and a test opens a sketch at the pole of a sphere and of a revolved NURBS Surface.

**Solved** (2026-12-05): at a pole, +x is the limit of S_u along the u of the origin from the side of the Face (section 2). Tested: a Surface Sketch opened at the pole of a dome on a sphere has its origin there and its x axis that limit, in space as in the flat; a NURBS of revolution laid flat from its pole puts the pole at (0, 0) and its meridian along +x, and lies as it does from its middle.

### P11. The residuals and the energy of the least strain

**Problem.** The implementation idea takes the principal strains as residuals and says they are quadratic in the control points. Principal strains are eigenvalues, so they are not quadratic. Separately, the energy Σ (λ² − 1)² charges only a bounded cost for compressing a direction to zero, so it does not resist folding: `FlatteningFolds` will refuse more often than an energy with a barrier would.

**Direction.** The residuals are the entries of L⁻¹ JᵀJ L⁻ᵀ − I with g = L Lᵀ (the strain in an orthonormal frame of the tangent plane): their sum of squares is tr(ε²) up to the constant factor, and they are quadratic in the control points. Whether the energy needs a barrier against folds is measured on Faces curved so strongly that they come close to folding.

**Solved when** the implementation idea names the residuals that are used, and the choice of energy is measured and recorded.

**Solved** (2026-12-04): the residuals are the entries of the strain in an orthonormal frame, √w · (S₁₁, √2 · S₁₂, S₂₂), whose squares sum to E; the energy is the plain tr(ε²) without a barrier, as nothing came near a fold on the reported fills and on patches of spheres, and folds are proven absent (Implementation ideas).

### P12. Angles on strained Faces are not shown as changed

**Problem.** On strained Faces, angles are measured in the flat (section 5), also where two curves meet, where an angle on the Faces exists. Lengths, on the other hand, are true lengths. Goal 6 promises that the user sees where the flat is not true, but the status line and the strain tint speak only of lengths.

**Direction.** Either an angle where two curves meet is measured on the Faces, as lengths are, or the status line and the strain tint also show how much angles change.

**Solved when** sections 5 and 13 state what an angle on strained Faces shows, and how the user sees it.

**Solved** (2026-12-05): angles stay conditions in the flat; the largest change of an angle, 2 · arcsin((λ₁ − λ₂) / (λ₁ + λ₂)), is shown in the status line, and the strain tint shows it per place (sections 5 and 13).

## History

- 2026-12-04: found in a review of [surface-sketch.md](surface-sketch.md) after its sign-off. The user's decision: the maintainer solves these problems during development. Signed off by the user.
- 2026-12-04 to 2026-12-05: all solved during development. The rules first went into the commit messages, while the documents were not to be changed; after an audit the user decided to write them into surface-sketch.md, and to centre the cut of P2 on the origin for rings of Faces too.
