# Sweep: the profile along a path

This document specifies how the sweep carries a profile along a path: which frame carries the profile, where the path starts, what happens at a corner of the path and where the sweep fails. The model is the default of CADFS ([library-goal.md](library-goal.md)): the profile turns with the path and keeps the position relative to the path in which it is drawn. The surfaces from a sweep are in [surface-features.md](surface-features.md); how the code is documented, in [writing-docs.md](writing-docs.md).

**When the selected region is also the path.** A circular path can cross a separate profile between the endpoints of its arcs. That is a valid location to carry the profile. A region bounded by those same arcs lies in the plane of the path. If a solid Sweep fails the axis check, compare the selected path entities with all sources of the outer boundary of the individual region. When every segment belongs to the closed path and every path entity contributes, identify the region in the error so the user can change the profile. Keep the geometric failure for a different boundary. This diagnostic adds no work to successful sweeps.

## Goal

The sweep builds what CADFS builds with the same profile and the same path: a profile in any position relative to the path (touching, oblique or off the path), along a path with tangent joints and with corners. At the start, in the library 31 parts failed first at a corner (`Operation.Sweep.PathCorner`), 14 at an axis outside the plane of the profile (`AxisNotInPlane`, 9 sweeps and 5 revolves), 3 at a path off the profile (`PathOffProfile`), 4 at a path from several sketches and 10 at a path from edges of a body.

## Principle

A path may follow sketch entities, Body Edges and construction Curves. The path field takes all three. For a surface sweep, preselected Edges remain profile contours. For a solid sweep, preselected Edges belong to the path.

The kernel deduplicates resolved Edges and joins them at their local tolerances, preserving each Edge name and parameter interval. A single chain can close on itself. Multiple chains must be open and join in space within the linear resolution. A branch or a gap fails as a path selection error. Ordering the Edge references by resolved identity makes the result independent of pick order. Building chains compares O(n²) endpoints and stores O(n) pieces for n Edges.

### 1. A frame carries the profile

For a turning or rotation-minimizing frame, a derivative of order k of a carried point uses angular velocity and its derivatives through order k − 1. A normal for tessellation needs only the velocity itself. The evaluator selects a Taylor expansion of one, two or three terms according to the requested order. Products of two expansions take k(k + 1)/2 scalar products of coefficients, with fixed space on the stack. All three orders use the same formula for the frame.

The profile is rigidly bound to a frame that runs along the path from the start of the path and does not turn about the tangent while doing so. On a planar piece that is the frame (N = B × T, B, T) with T the tangent and B the normal of the plane of the piece; a straight piece has no plane, every normal gives the same motion, a translation. Each piece moves what lies at its start onward with its own frame: M(v) = F(v) · F(v₀)⁻¹.

The profile keeps the position relative to the frame in which it is drawn. It need neither touch the path nor be perpendicular to it. The twist additionally turns it about the tangent, proportionally to the arc length. The profile may also be the wall of contours of a thin sweep: a profile like a region, swept by every rule here as one ([thin-features.md](thin-features.md), section 5).

A piece moves the profile in one of three ways, which give the same product: a translation (straight piece without twist), a rotation about the axis of a circular arc without twist, and any other motion along the curve (sweep surface). The surface that an edge of the profile sweeps is analytic where it is (plane, cylinder, cone, sphere, torus), otherwise the exact sweep surface. For a rotation it is the surface of revolution of the edge: analytic where the edge lies in a plane through the axis or is a line across the axis (which sweeps its plane), otherwise the sweep surface along a circle about the axis, the same rotation; this also holds for an ellipse that turns about an axis in its plane. This way the revolve also turns about an axis outside the plane of the profile. The one place that chooses the surface of a curve carried along a spine, `GeometricAlgorithmsCurve::sweep_along`, also takes a line carried without twist to an analytic surface: a plane along a straight spine, along a circle whose frame lies across its direction the cylinder or the cone that its turn about the axis gives where the line lies in a plane through the axis on one side of it, and along a helix on a cylinder, whose frame about its axis is the screw, the cylinder about that axis where the line runs along it: the screw turns the line about the axis and moves it along itself, so it stays on its cylinder, and its side lines are the helices of its points over all the turns. A line across the axis turns into a plane on which the side lines are circles, not lines along u as the side lines of a sweep surface are, so it stays a sweep surface there. The ruling of a drafted Face is carried that way ([draft.md](draft.md)). The tube of Pipe Cut is a circle carried along an Edge in the same way ([pipe-cut.md](pipe-cut.md)).

The pieces of a path may lie in different planes: each piece has the normal of its plane as the direction its frame takes the binormal from (`SweepPath::directions`), a path of curves of several sketches the normal of the sketch of each curve. Across a tangent joint between two planes the frame continues without a jump; at a corner it turns about t₁ × t₂ as in a plane.

### 1a. Tangency at a joint

At a point displaced by **r** from the path, the velocity of the carried point is **T** + **ω** × **r**, where **T** is the unit path tangent and **ω** the angular velocity of the frame per unit of path length. The tangent plane of the side Face is spanned by this velocity and the tangent to the profile. A common **T** can therefore give different tangent planes on the two sides of the joint. An oblique profile can have a crease beside a smooth Edge at the same transition from a line to an arc.

| Copy of a profile Edge | Classification |
| --- | --- |
| Open path end, mitre or copy shared by multiple joints | Leave its smooth flag clear. |
| Ordinary interior joint, including the closing joint of a periodic Sweep | Compare the oriented normals of both Faces along the Edge after attaching the Lanes. |
| Normals agree within the angular tolerance at every sample | Mark the Edge smooth. A jump in curvature alone is allowed. |

The check uses the same sampling and tolerance as the Fillet operation. It requires one temporary Edge ID per eligible copy and at most two normals per sample. As elsewhere, a change between sample points can escape detection. The [transverse creases](../kernel/parts/bugs/round-the-creases-at-an-oblique-sweep-joint.test.toml) and the [rail crossing the joint](../kernel/parts/bugs/round-the-rail-through-an-oblique-sweep-joint.test.toml) exercise both directions of rounding on one Sweep.

### 2. A corner is a mitre

At a joint where the tangents t₁ (end of the piece before) and t₂ (start of the piece after) do not pass tangentially into each other (angle times length of the shorter piece above the linear resolution, the rule of `CurveChain::joint`), the frame turns about the axis b = t₁ × t₂ through the corner point c by the angle θ between t₁ and t₂. Each of the two pieces is continued up to the mitre plane or cut off before it: the plane through c with the normal t₁ + t₂, which bisects the angle. CADFS builds exactly that; its STEP files have only planes and the cylinders of the profile at the corners, and it names the edges on the mitre (`MID_CAP_EDGE`).

The reflection in the mitre plane maps t₁ to −t₂, and the rotation about b is the reflection in the plane perpendicular to t₁ followed by the reflection in the mitre plane. Therefore the side line of a point p of the profile along t₁ meets the mitre plane in the same point as the side line of its rotated image along t₂, for every profile, including an oblique one or one off the path. The copy of the profile on the mitre plane is the same curve from both sides: the profile projected onto the plane along the tangent (an affine map: line → line, circle and ellipse → ellipse, spline → spline with the same knots; `Curve::projected_along`), with its curve in the parameter space of both side faces in closed form (`Extruded::section`).

A piece is continued beyond its end by the translation along its tangent at the end. For a straight piece without twist that is the same motion: its side faces lie on the same surfaces, their side edges reach from mitre to mitre. For a curved or twisted piece the continuation would be a further face on the outside of the corner and the cut on the inside an intersection curve of the side surface with the mitre plane; that is not built (error `PathCorner`). Neither is a mitre cutting back into a piece before the straight one: every point of the profile must travel more than the minimum size on the straight piece from mitre to mitre (otherwise `TooShort`).

### 3. The profile runs forward

Every point of a profile with a face that moves moves through the plane of the profile (a profile of curves also across itself within it, section 3a), all to the same side: the component J of its velocity along the co-moving normal of the profile has the same sign everywhere and lies outside the tolerance (`SweepMotion::normal_speed`). Per arc length of the path, with the coordinates (x, y, z) of a point and (n_x, n_y, n_z) of the normal in the frame at the start of the piece (x along N, y along B, z along T), κ the curvature of the path about B, ω the rate of the twist and, rotated by the twist θ, x′ = x cos θ − y sin θ, n′_x = n_x cos θ − n_y sin θ:

J = n_z · (1 − κ · x′) + κ · z · n′_x + ω · (n_y · x − n_x · y)

The tolerance is that of the profile times (max |κ| + |ω|): J divided by this rate is a distance, for a perpendicular profile the distance from the center of curvature, for a rotation the distance from the axis. J is enclosed with interval arithmetic over cells made of a piece of an edge of the profile and a piece of the path, and split until every cell is clear. For fixed v, J is affine in the point, so a straight edge is enclosed by its two ends, and where these show both signs only the piece of the path is split. This one rule replaces the three earlier checks (center of curvature, helix of an oblique profile, "not perpendicular to the path") and holds for every profile, including oblique and off the path.

Since J is affine in the point, the volume of a piece is the area of the profile times the integral of J at the centroid over the path. If the centroid lies on the path, it is area times length times cos φ; for a rotation about an axis outside the plane it is angle times area times |n · (a × (c − o))|, Pappus for a skew axis. The tests check this.

Two kinds of points are degenerate and take no side: a point on the axis of a rotation whose axis lies in the plane of the profile does not move (no side edge, no side face, one vertex, as before); a point whose J lies within the tolerance but which moves (its velocity outside the tolerance, `SweepMotion::velocity`) moves along the plane. That is the boundary of a profile on one side, e.g. an edge on the line along which a rotation about an axis parallel to the plane moves the points in the plane. It is admissible only where the surface of the edge stays regular there, an analytic surface of revolution; a sweep surface is regular only where its points move through the plane.

### 3a. What moves across itself: a face through its plane, a curve across its tangent

*Signed off by the user on 2026-12-08.*

The sweep is the product of the cells of the profile with the path ([surface-features.md](surface-features.md), principle 1), and a product cell exists where its factor moves across itself: a face through its plane (rule 3 above, J), an edge across its own tangent. The rule 3 is therefore the rule of a profile with a face, whose area sweeps no volume in its plane. **A profile of curves needs no J: its edges may move within their plane too, and the sheet then lies in it.**

For a translation by v of a profile of curves (the cases at the end of this section say what else is built), with N the normal of the profile and t̂ the unit tangent of an edge in the running direction of its contour:

1. **The height decides the regime.** Where the height of the translation over the plane of the profile (the shortest travel of a point from plane to plane times v̂ · N) reaches the minimum size, the profile moves through its plane, as in rule 3: the front of the sheet is the right of its contour seen from N, whichever way the motion goes. Where it does not, a profile with a face fails as `TooShort` (it sweeps no volume), a profile of curves moves within its plane, rule 2.
2. **Within the plane** a point of an edge moves across the edge by c = (t̂ × v) · N = t̂ · (v × N): the strip the edge sweeps is as wide, and lies in the plane. c must reach the minimum size at every point (`TooShort` with the narrowest width otherwise: the edge runs along the motion somewhere), and have one sign over the whole profile (`Folds` otherwise: the strips of two edges, or of two places of one, lie on each other: a hook that turns back across the motion, a circle). c is bounded per cell of an edge by the cone of its tangents and halved where it is not clear of both signs.
3. **The front** of a sheet that lies in its plane is the product of its contour with the motion, t̂ × v (the loop of the lane of a side face then runs counterclockwise seen from the front, as everywhere). A contour run the other way, or a motion reversed, gives the other front. The sign of c is that of (t̂ × v) · N.
4. **Corners.** The faces of a segment next to a corner end on the plane of the corner, which cuts a profile in its plane in a line, not in copies of its edges: such a segment is not built (`PathCorner`).

| Profile | Motion | Result |
|---|---|---|
| curves, height over the plane reaches the minimum size | translation | through the plane: front right of the contour (rule 3), as before |
| curves, height below the minimum size | translation across every edge to one side, c ≥ minimum size | a sheet in the plane: one planar face per edge (neighbouring ones on one plane become one), front t̂ × v |
| curves, height below the minimum size | an edge runs along the motion, or c < minimum size somewhere | `TooShort` with the narrowest width |
| curves, height below the minimum size | the contour crosses the motion to both sides | `Folds` |
| curves, height below the minimum size | translation of a segment next to a corner | `PathCorner` |
| curves, height below the minimum size | a turn or a curved piece whose points stay in the plane (a curve about an axis across its plane, along an arc in its plane) | not built: `CrossesAxis` or `Folds` as before |
| a face, height below the minimum size | translation | `TooShort`: no volume |

The extrude of surfaces takes this where its direction lies in the plane of the sketch ([extrude-start-draft.md](extrude-start-draft.md), section 7); the sweep along a path piece that lies in the plane of the profile takes it as the translation along the straight piece.

### 4. Where the path starts

The frame starts where the profile lies on the path:

1. at an end of an open path (at a joint of a closed one) in the plane of the profile, the nearest to the profile,
2. at the crossing of the path with the plane of the profile that lies nearest to the profile, if it lies nearer by more than the linear resolution than such an end or there is none: then the sweep runs over the whole path to both sides of the profile,
3. otherwise, if the path does not reach the plane, at the end of the path nearest to the profile (for a closed path at its joint nearest to it); the profile keeps its distance.

### 5. The profile of a surface

A surface sweeps curves, and any curves that lie in one plane: the regions and curves of a planar sketch, curves of one spatial sketch, or chains of edges of bodies (the edges stay as they are; the sweep takes copies, as the loft does). Curves of a sketch and edges are not mixed. A planar sketch gives the plane. For the others the plane is read from the curves, by the plane rule ([surface-features.md](surface-features.md), "The plane rule"): the plane they lie in, turned to the side of the course; for curves on one line, the plane through the line that the course leaves most steeply. The course is the tangent of the path at its point nearest to the middle of the box of the curves. Principles 3 and 4 then hold with that plane.

| Curves | Plane | Error |
|---|---|---|
| planar sketch | that of the sketch | |
| regions of a spatial sketch | that of the regions ([spatial-regions.md](spatial-regions.md)) | `Sketch.NotInOnePlane` for regions or curves beside it |
| spatial sketch or edges, in a plane | that plane | |
| spatial sketch or edges, on one line | through the line, across the course | `ProfileAlongPath`, where the line runs along the course |
| spatial sketch or edges, in no plane | none | `ProfileInNoPlane` (open point below) |
| edges that branch | none | `ProfileBranches` |
| curves of a sketch and edges | none | `ProfileOfSketchAndEdges` |

Curves in no plane are open: principle 3 keeps every face regular only for curves in the plane of the profile. A curve off it can run along its own motion, so they need a rule that asks for the velocity of every point to cross its curve.

A solid sweeps regions of a planar sketch, or regions of a spatial sketch that lie in one plane ([spatial-regions.md](spatial-regions.md)).

### 6. The path

The path is a chain of curves of one or several sketches and of construction curves (a helix, a projected curve: each a chain of its own, whose pieces the path takes, [curve-features.md](curve-features.md), principle 6). The curves of a sketch connect where their ends coincide (`Sketch::paths`); the chains of several sketches and the construction curves connect in space where their ends lie within the linear resolution, the accuracy with which sketches are solved (`SketchPath::joined`). Each piece of a sketch is a line, a circular arc, an elliptical arc or a spline, rational or not, however far its tangent turns; it carries the profile by the frame of its plane. A spline of a 3D sketch that leaves every plane has no direction of its own and carries the profile by the direction the sweep is given for such curves (an axis, an edge, a face or a plane, made perpendicular to the tangent, principle 5, row 3 of [space-curves.md](space-curves.md)) or, without one, by the frame that does not turn about its tangent (rotation-minimizing, row 4), which in a plane is the frame of the plane (section 7). A helix carries the profile by the frame about its axis, the direction of its frame, the screw on a cylinder (principle 5, row 2); its turns are proven apart by the height along the generator that the motion keeps (open points of space-curves.md).

**The spine.** The frame that carries the profile needs the fourth and fifth derivatives of the path in closed form: the side faces are sweep surfaces, whose third and fourth derivatives take them. Every sweep (of a profile, `SweepPath::new`; of a control cage of a SubD, `carry_along`) therefore carries its profile along the spine of each piece (`GeometricAlgorithmsCurve::spine`, `GeometricAlgorithmsChain::spines`), one rule in one place for all of them:

- A curve that has these derivatives in closed form (`Curve::has_higher_derivatives`) is its own spine: a line, a circle, an ellipse, a NURBS curve (a rational one by the quotient rule from its numerator and its weight, so that an exact conic is a path like any spline), and a Curve on a Cylinder or a Cone along a straight line of its parameter plane (a helix, a circle, a generator).
- Every other curve, a Curve on a Surface (the image of a curve of a Surface Sketch, an Edge on an offset Surface or on a Surface of a fill), is taken by its fit in space: the point and the first derivative of the curve held at both ends (`Nurbs::fit_with_ends`), so that the spine starts, ends and meets its neighbours in the chain as the curve does, and between them within `FIT_TRUE_ACCURACY` (1.6 · 10⁻⁶ mm) of it. A closed path of that one curve gets a periodic fit.

Who carries the deviation: the sweep builds every Face, Edge and Vertex on the one spine, so they agree with each other exactly and lie within the deviation of the fit, below the linear resolution and so within the least tolerance of an Edge or a Vertex, of where the curve would put them. A point of the profile at a lever from the path moves as well by that lever times the angle by which the frame of the fit turns away from that of the curve: a deviation of the shape alone, the same for every Face, which no check bounds numerically. A circle about the path in its normal plane (a tube) is the exception: the frame of the spine keeps it in the normal plane of the spine and turns it only about the tangent, which maps it onto itself, so the tube is the set of points at its radius from the spine and lies within the deviation of the fit of the tube about the curve. A fit that does not reach its accuracy fails as `UnsupportedPath` (in the sweep of a cage as `PathUnsupported`).

A closed path brings the profile back turned about the tangent at its start by the twist over its length and by the turn its frames gather around it: none for a path in a plane, whose frames turn about its normal alone; in space the pieces in different planes, the corners about different axes and the frame that does not turn about the tangent turn it about the path as they go round. The path closes where both together make whole turns (within the tolerance at the lever of the profile), and the rate is set so that they do exactly. The feature makes up for the turn of the frames by the least twist that does, spread evenly over the path, so that the twist given counts on top of it and a path without one closes; a path with a corner takes no twist, and keeps the turn of its frames. Where the path does not close, it fails as a twist that does not close (`TwistDoesNotClose`), and the feature unites the halves of the path cut open at the profile.

### 7. The frame along a spline whose tangents turn far

**One side Face per segment and Edge of the profile, however far the segment turns.** The alternative, a side Face per piece of the segment whose tangents turn less than a right angle, is not taken: the number of pieces changes when the user drags the spline, so Faces and Edges would appear and vanish, and with them the references of a Fillet or a sketch on them; and every tube would have seams that mean nothing.

The frame that carries the profile is given by a direction d: N = (d × T)/|d × T|, B = T × N. Where the segment has a direction (the normal of its plane, the one the user chose), the frame is defined along the whole segment, and nothing depends on how far the tangents turn. The frame that does not turn about the tangent takes d as a reference alone: it is the frame by d, turned about T by ψ(v) = −∫ (d · T)(T′ · N)/|d × T| ds, and the motion does not depend on d. But the frame by d is defined only where no tangent runs along d, so one d serves tangents within a cone narrower than a right angle, not more. The rule:

1. **The reference changes along the spine.** The range of the segment is divided into sections with a direction each (`Reference::Sections`). The division is one of the calculation, not of the topology: no Face, Edge or name knows of it.
2. **The frame by the reference does not jump where it changes.** At the start of a section the new direction is the one across the axis of the tangents of that section that gives the same N as the old one: d = ± N × a. So the frame, ψ and all enclosures go on from one section to the next as if there were one reference, and the angular velocity, from which every derivative comes, holds no d at all (ω = T × T′).
3. **Around a closed spine it jumps once.** After one round the frame by the reference comes back turned against the one it started with by an angle δ, which no choice of directions avoids: the frame that does not turn about the tangent comes back turned itself, by β = ψ over a round, modulo whole turns. ψ jumps by δ there, at the place where the profile lies, so that the motion is continuous and repeats itself with every round.
4. **A closed segment closes by its structure.** `Twist::Turns` with k turns over n rounds means the angle 2π · k/n against the frame at the start after every round, so the motion makes up for β: the rate is 2π · k/(n · L) − β/L.

| Segment | Reference | Beyond its ends |
|---|---|---|
| line, arc, ellipse, spline in a plane | the normal of the plane, along the whole spine | the whole spine |
| with a direction chosen, or a helix about its axis | that direction, along the whole spine | the whole spine |
| spline in space, tangents within 85° of an axis | one direction across that axis | as far as the direction keeps 5° to the tangents, at most 8 times the range |
| spline in space, tangents that turn further | halved until the tangents of each section lie within 45° of an axis, one direction each | the same, from the direction of the first and the last section |
| closed spline in space, over a whole round | the same from the place of the profile on, the sections repeat with every round | without end |
| part of a closed spline | as an open spline | as an open spline |
| spline in space that turns round within 2⁻²⁰ of its range: a cusp but for the linear resolution | none, as the frame behind it could stand either way; refused as `Folds`, since the centre of curvature lies on the path there | |
| spline that is straight to the linear resolution and runs back on itself | none for the same reason: no plane says about which axis it turns round; refused as `Folds` | |

The 45° of a section: the frame by d then turns about T at most as fast as T turns, so the bounds of that turn, which every enclosure of the side Face takes, stay of the order of the curvature. At 85° they are eleven times as large. A segment that one direction serves keeps it, with the 85° it always had, so that its sweep is the same to the last digit.

What reads the reference, and what the change costs there: the evaluation of a place (the direction at v, a binary search among the sections), the integral of ψ (one more piece per change), the box of the frame over a range, its rates and the range of ψ (the hull over the sections that meet the range, as the frame goes on between them; one section in all but few ranges of a search). The derivatives, their enclosures, the fits for STEP, offsets and Fillets take ω and the frame and see no change. Two motions along one spline are the same motion whatever ranges they were made for (`SweepMotion::moves_as`).

### 8. The sections of a sweep stay apart

*A sweep that touches or runs through itself is refused, or built as the union of its pieces where the path has several segments and two of them meet.*

Rule 3 (J > 0) keeps the sweep from folding in the small. A path that turns far can also bring the profile back to where it was: a loop closer than the profile is wide, a coil whose turns touch, the end of the path in the side of the tube. The general check of a Body ([self-contact.md](self-contact.md)) asks of two different Faces only those that share no Edge or Vertex, and a Face against itself by the sections of this section. In a sweep that is not enough: the wall of a tube is one Face or two that share their side Edges, every side of a triangle shares an Edge with every other, and each cap shares an Edge with every side. So the sweep decides it from what it is, a product: it runs through itself exactly where two of its sections (the profile carried to s and to t along the path) meet.

1. **The side the path runs to tells on which side of a plane a point lies.** A point p of the profile moves with the velocity v = α·T + λ: along the tangent, and across it only by the twist τ and where the profile leans, |λ| ≤ τ·g + κ·h with g its distance from the tangent, h that from the normal plane and κ the curvature. Rule 3 says that J = v · n > 0 for the normal n of its own section. For the normal m of any other section follows v · m = J·(m_T/n_T) + λ · (m_⊥ − (m_T/n_T)·n_⊥), with m_T, n_T the parts along the tangent and m_⊥, n_⊥ those across it. Without a twist and for a profile across the path λ is 0, and the sign of v · m is that of m_T alone.
   - **A stretch does not meet itself** where its tangent turns by less than a right angle and the first term outweighs the second: each section lies behind the planes of those after it.
   - **A section between two parts tells them apart** where its plane has all sections of the one behind it and all of the other ahead of it. While the tangent of a part runs to one side of the plane, the distance of p from it grows or falls all along but for the second term, so the section at one end of the part decides for the whole part, and there the distance is affine in p.

   No bound of J enters, which would be as loose as a part is long: the proof costs the same however near the profile comes to the centre of a bend.
2. **About an axis** in the plane of the profile the sections are half planes, one behind the other up to half a turn.
3. **Two parts beside each other** are apart where their boxes are, or their extents along one of the axes of the two frames or along the line between their middles.
4. **What no rule decides is halved,** each part of a segment against itself as its two halves and these against each other. Two parts that are short beside the width of the profile are also apart if the side Surfaces over them are, as two Faces are proven apart (`EnclosedSurface::is_apart_from`), and the caps from the side Surfaces, trimmed by the profile. What is still open at an eighth of the width touches within the tolerance or runs through itself: refused.

A regular sweep that meets itself does so on its boundary first, a side with a side or a cap with a side; two caps are not asked.

| Pair | Asked by |
|---|---|
| two places of one segment | this rule; for a helix the closed form of its turns (`TurnsOverlap`); never for a line or an arc |
| two neighbouring segments that join tangentially | this rule; not for two lines, nor for two arcs about one axis that together make at most a whole turn |
| a neighbour of an arc whose axis the profile reaches | this rule; the axis itself lies in every section of the arc, so the section at the joint touches all of them there, which is no fault |
| two neighbouring segments at a corner | nothing: the plane of the mitre lies between them |
| the start and the end of a path in the side of its first and last segment | this rule |
| all others (segments that do not join, the start in a later segment, the start and the end) | the general check: they share no Edge or Vertex |

| Result | |
|---|---|
| a segment meets itself, or a cap meets its own segment | `MeetsItself` with that segment, refused |
| none meets itself, but two neighbouring segments meet, or a cap meets the segment beside its own | `MeetsItself` with both; the feature unites the pieces of the path and warns, as it does where segments meet that do not join |

### 9. A profile that keeps its direction

*The page offers it as the orientation "Keeps its direction" (`SweepOrientation::Kept`); the default is the frame of principle 1 (`SweepOrientation::FollowsPath`).*

**The principle: the sweep is the sum of two curves.** A point C(u) of the profile and a place T(w) of the path give S(u, w) = C(u) + T(w) − T(w₀), with w₀ where the profile lies. Nothing turns, so S has no mixed derivative, S_u is the tangent of the profile and S_w that of the path wherever one looks along the other curve. Three things follow, and they are what the choice is for:

- **Joints inherit their order.** Where two pieces of the path meet with equal tangents and curvatures, every pair of side Faces beside that joint does, and the same holds for two segments of the profile. No fit, no Fillet and no condition between the two directions is involved. A profile that turns with the path loses that at every point off the path (section 1a).
- **The volume is the area of the profile times the height of the path over its plane** (Cavalieri), not the length of the path.
- **A corner of the path needs no mitre.** The copy of the profile at the corner is the profile itself, moved there, from both sides: the side Faces of both pieces end on it, in the plane of the profile, whatever the angle and whether the pieces are straight or curved. Only a path that runs straight back is refused (`PathCorner`), as with frames.

**The Surfaces are as simple as they are** (`GeometricAlgorithmsCurve::sweep_along` with `SweepMotion::translating`):

| Edge of the profile | Piece of the path | Surface | Cost |
|---|---|---|---|
| line | line | Plane | constant |
| line | a curve in a plane that contains the direction of the line | Plane, the curve as its PCurve | the curve once per side |
| line | circular arc across the line | Cylinder | constant |
| line | any other curve | Extrusion of the piece of the path along the line | that curve once |
| any curve | line | what Extrude builds: Cylinder or Extrusion | that curve once |
| B-spline | B-spline | NURBS Surface: the knots and degrees of both curves, the points P_i + Q_j − T(w₀) | n · m points for n and m of the curves; for a single-span quintic along another one 6 × 6 |
| B-spline, one of them with weights | B-spline | the same with the weights a_i · b_j | as above, four numbers per point |
| circle or ellipse | circle, ellipse or B-spline (and the other way round), or a Curve on a Surface | the sum itself: a Sweep Surface whose motion does not turn (`Binormal::Still`) | the two curves; an evaluation is one of each and an addition |

Why the last row is no rational NURBS Surface: a circle is a rational quadratic only in pieces of less than half a turn, and in a parameter that is not its angle. A whole circle would bring knots of multiplicity two into a Surface that has every derivative, and a Face of an arc would no longer have the parametrization of its Edge. The motion that does not turn costs no Surface type of its own: it is the Sweep Surface without its frame, so all bounds and enclosures are those of the two curves added up. The NURBS form is taken only where the bound of its regularity holds over the whole Face; otherwise the sum is taken as well.

**When the sum is a sweep at all** (`operations/src/sweep/kept.rs`). A point must arise once, and the tangents of both curves must never run along each other. Two cases give both, and every other path is refused:

| | Condition | What it serves |
|---|---|---|
| A | The path crosses the plane of the profile one way: the height over it grows, or falls, all along the path. The height of a point then tells its place on the path. | solids, walls, sheets |
| B | The path lies in a plane, does not meet itself, and every contour crosses that plane one way. The height over the plane of the path then tells the place on the contour. | sheets only: a contour around an area does not run one way |

In case B the path may run along the plane of the profile, turn back through it (an arch) and close. The conditions are decided by the cones of the tangents, halved where a cell is not clear, with the resolution of a Point at the lever of the size of the profile. They are sufficient and not necessary: an open contour whose tangents never run along those of the path may still be refused where neither curve crosses the plane of the other one way.

| Path | Solid or wall | Sheet |
|---|---|---|
| rises, with or without bends and corners | built | built |
| runs along the plane of the profile somewhere, also in one point (the end of a quarter arc) | `AlongProfile` with the piece | built in case B, otherwise `AlongProfile` |
| the next piece runs back through the plane of the profile | `Reverses` with that piece | the same |
| closed | `ClosedPath`: it must come back through the plane | in case B a tube without ends, otherwise `AlongProfile` or `Reverses` |
| in a plane and meets itself | does not arise in case A | `MeetsItself` with the two pieces |
| one straight piece | the sweep of principle 1, to the last bit: a translation either way | the same, within its plane as in section 3a |

What sections 7 and 8 do for frames is not needed: there is no frame, and a path of case A cannot come back to itself. Wherever a contour of the profile meets itself, the sheet does (`CrossesItself` with the two Edges).

**Twist and direction do not apply.** Both say how the frame turns. The page does not show them for this orientation, choosing it sets the twist to 0 and drops the direction, and the kernel drops both from any request (`SweepFeature::with_orientation`), so a file never holds a number without a meaning.

**File and protocol.** `orientation` of the spec of a sweep is `"followsPath"` or `"kept"`; a file without it holds a sweep that turns with the path, as every file written before. `keepProfileOrientation` of CADFS is translated to it.

**The example it is built for:** two walls joined by one quintic whose first and last three control points lie on the walls, along a line, a quintic with ends of equal curvature and a ramp. It gives 9 Faces: 5 Planes, 3 Extrusions and one NURBS Surface of 6 × 6 points. The part test [a front of class A](../kernel/parts/sweep/a-front-of-class-a-that-keeps-its-direction-along-a-bend-and-a-ramp.test.toml) holds it as a solid; what is measured at its joints is under History.

## Cases

| Case | Result | Error |
|---|---|---|
| tangent joint | Each copied Edge takes its smooth flag from the two incident Faces. | |
| corner between two straight pieces without twist | mitre: the copies of the edges on the mitre plane, the side edges from mitre to mitre; side faces of both pieces on the same plane become one face | |
| corner next to a curved or twisted piece | not built | `PathCorner` |
| corner at which the path reverses ((π − θ) times length of the shorter piece within the tolerance) | no mitre plane | `PathCorner` |
| the mitres of a piece meet in the profile or touch it (a point travels at most the minimum size) | | `TooShort` |
| edge whose copy on the mitre has no exact form (curve on a surface, rational or periodic spline) | | `Unsupported` |
| profile oblique to the path | the frame carries it | `Folds`, where J becomes zero or changes its sign |
| profile off the path | the frame carries it | as for oblique |
| curves moved by a straight piece within their plane, across every edge to one side | a sheet in the plane, front t̂ × v (section 3a) | |
| the same, an edge along the piece, or the contour across it to both sides | | `TooShort`, `Folds` |
| rotation with the axis in the plane of the profile, profile on both sides | | `CrossesAxis` |
| rotation with the axis outside the plane (revolve, circular arc without twist) | surfaces of revolution where analytic, otherwise sweep surfaces along a circle about the axis | `CrossesAxis`, where J changes its sign |
| edge on the line along which a rotation about an axis outside the plane moves the points in the plane | valid, its surface touches the plane of the profile | `CrossesAxis`, if its surface would be a sweep surface |
| a piece carries the profile to the other side than the pieces before | | `Reverses` |
| path does not reach the plane of the profile | start at the nearest end | |
| spline piece whose tangent turns far, in a plane, in space or closed | one side Face per Edge of the profile, as for every segment (section 7) | `Folds`, where a bend is tighter than the profile allows; `MeetsItself`, where the path comes nearer to itself than the profile is wide (section 8) |
| rational spline piece (an exact conic, an imported curve) | its own spine, carried as any spline by its derivatives from the quotient rule | as for a spline |
| fitted path: a piece that is a Curve on a Surface (the image of a curve of a Surface Sketch, an Edge on an offset Surface) and no helix | carried along its spine, the fit with its points and tangents held at both ends, within `FIT_TRUE_ACCURACY`; every Face, Edge and Vertex on the spine | `UnsupportedPath`, where the fit does not reach its accuracy |
| Curve on a Surface that has its higher derivatives but is no helix about its direction (a helix with another direction, a line or a circle on a cylinder) | not built | `UnsupportedPath` |
| spline in space (in no plane) | the frame that does not turn about the tangent, integrated along it, with a reference that changes where the tangent turns far (section 7) | |
| spline in space with a direction chosen | the frame by that direction made perpendicular to the tangent | `TangentAlongDirection`, where its tangent runs along the direction |
| closed path whose frames come back turned (in space) | closed by the least twist that makes up for that turn, spread over the path, with the twist given on top | a path with a corner takes no twist: `TwistDoesNotClose`, the feature unites the two halves |
| helix, on a cylinder or a cone | one segment, the frame about its axis (the screw on a cylinder); one side face per edge of the profile over all its turns, a cylinder for a line along the axis of a helix on a cylinder | `TurnsOverlap`, where the profile spans not less than the distance of the turns in the height the motion keeps, or reaches the axis |
| path of curves of several sketches | the chains of the sketches connected in space, each piece with the normal of its sketch | sketch `NotAChain`, where they form no chain |
| elliptical arc reaching the rotation axis at an end | interpolate its meridian and turn it as a NURBS Surface, with the original angle along each parameter | `Unsupported` if regularity away from the pole fails |
| B-spline with weights or without (a spline, a conic) turning about an axis in its plane | a NURBS Surface: along the curve exactly the curve with its weights, across it the spline of the turn ([sketch-spline.md](sketch-spline.md)); a pole at an end on the axis | `Unsupported` if regularity away from the pole fails |
| ellipse off the axis (or another Edge without an analytic surface of revolution) turning about an axis in its plane | sweep surface along a circle about the axis | `Unsupported`, where an Edge of another kind reaches the axis (there the surface would not be regular) |
| path of edges of a body | open | not translated in the translator |
| `keepProfileOrientation` (the profile keeps its direction in space) | the sum of the profile and the path (section 9) | `AlongProfile`, `Reverses`, `ClosedPath` for a solid, `PathCorner` where the path runs back; for sheets also `MeetsItself` |

### Revolving a curve to the axis

The meridian of an ellipse is an open spline that interpolates positions and endpoint tangents at equally spaced angles; a B-spline is its own meridian. The turn uses the same spacing rule as the meridian with the radius of rotation in place of its major semi-axis. For an ellipse each receives half the fitting accuracy. Project an end within the Edge tolerance to the axis. If its adjacent control point also lies within tolerance, project that control too. Moving controls by at most the tolerance moves the curve by at most that amount. This closes the whole end row exactly, even for an oblique axis. At tangency the neighboring row collapses too, giving a [second order pole](nurbs-extension.md#regularity-at-a-collapsed-side).

Both rim PCurves retain the original meridian parameter. The cost is linear in the number of meridian intervals for interpolation and a tensor product net with a regularity proof per pair of knot intervals. Away from the axis the regular Sweep Surface remains exact.

### A transverse rim at the join of two swept Faces

Two segments of a twisted Sweep can meet on a straight rim. A search on their extended Surfaces can also find a nearly tangential point just beyond that rim. The rule for a known intersection branch applies to all Surfaces.

| Branch and candidate | Does the branch account for the point? |
|---|---|
| Tangential along the branch | Yes within the second-order reach or the sum of the search and branch tolerances. |
| Transverse, and the point projects within tolerance onto both restricted Surfaces | No. Keep the point for classification as a possible crossing. |
| Transverse, beyond at least one range | Only if the point is within the sum of the tolerances of the branch and the search, and its parameters represent the same place on both Surfaces as the foot on the branch. |

For a transverse branch the check costs a projection onto its Curve. Only a nearby candidate beyond a parameter box needs the check of the two places and up to two restricted Surface projections. No additional data is stored per Face.

### Finding a Point on a swept Surface

Projecting a Point onto the spine locates its section exactly when the profile lies in the normal plane through the spine. An oblique or displaced profile can put the true station elsewhere. A local minimum on the opposite side of the swept tube can then hide an intersection with an Edge. To check the plane, project the full profile range onto the spine tangent at the initial station and compare both extreme heights with the spine height.

| Result of the search from the spine | Next step |
| --- | --- |
| The distance meets the projection target | Keep the result. |
| Newton converged and the profile lies in the normal plane | Keep the nearer of the start and the refined result. |
| Newton failed or the profile reaches beyond the plane | Compare the candidate with the general projection over the finite region that can still contain a nearer Point. |
| That region remains unbounded | Keep the best section candidate. |

On a helical screw the candidate distance and the axial extent of the profile bound the turns to search. The additional search costs the span areas in this region. A periodic profile without finite limits needs only one period.

### Two places of a side Edge on one Face

A square swept around a closed path with a quarter turn carries each corner to the next. All four corners therefore trace one closed Edge and the four sides form a single Face. Both Lanes of the Edge belong to that Face. Each Lane supplies its own place on the Surface. A query by Face identity alone cannot tell the two places apart.

A Fillet or chamfer along that Edge must preserve both contact Curves and leave a closed ring without introducing a Vertex at the start of the path. A transverse cut through the ring can meet the same Face several times. When a Fillet on the cut reaches the winding Edge, it can consume a Face of the cut while the genus stays one. The regression sweeps exercise both regimes on the same saved notch and check that increasing the radius removes more material.

## Naming

The cells stay what they are (`SweepCell`): the copy of an edge at a mitre is `EdgeCopy(edge, joint)` and gets its name at the end of the feature from the two side faces around it, like every copy at an inner joint. CADFS calls it `MID_CAP_EDGE` with the edge of the profile and the vertex of the path at the corner; the translator translates that into the edge between the side faces of the edge along the two curves of the path that end at this vertex.

## Open

- The quarter-turn regressions cover sharp side Edges. A smooth side Edge used twice by the same Face and overflow across that Edge still need separate coverage of support changes, end caps and Edge continuation during sewing. The choice at either Lane must preserve the place on the Face.
- A blend Surface that covers more than one period of a closed intersection Curve can trace both copies in the overlap. Any reduction in that work must preserve genuinely distinct places on a swept Face.

- **Mitre next to curved pieces and back into earlier pieces:** the continuation of a piece by translation on the outside and the intersection of its side surfaces with the mitre plane on the inside. This requires faces whose boundary is the intersection curve of a sweep surface with a plane; the general path would be the union of the pieces between the corners, each with its continuation, cut at the mitre planes.
- **Mitre that exactly touches the profile:** a point of the profile with zero travel between two mitres (e.g. a circle whose radius equals the length of the piece up to the corner) gives a side face whose boundaries touch in a point. CADFS builds it; the kernel fails with `TooShort`.
- **Paths of edges:** the frame according to principle 1 runs over pieces in different planes; open are references of the path to edges of bodies (`CAP_EDGE` in the translator), their chain and the naming of their side faces.
- **Curves on Surfaces that are their own spine but no helix about their direction** (a helix along another direction, a line or a circle on a cylinder): they have their higher derivatives and are their own spine, and the motion refuses them (`UnsupportedPath`). The general case is the one of a NURBS piece: the frame by the direction or the frame that does not turn; only a helix about its direction is the screw whose turns are proven apart. That needs the check of the screw (`helix_of`) to take the direction of the frame as well, since a helix carried about another direction is no screw. Until then a 3D sketch converts such an Edge into its fit, a NURBS curve the sweep takes, while a Surface Sketch hands it on as it is.
- **The shape deviation of a fitted path:** the lever of a profile point times the angle between the frames of the fit and of the curve is not bounded by a check; a bound would take the angle of the tangents and of the curvature vectors of the fit at its places of measurement.
- **A profile that keeps its direction, beyond the two cases of section 9:** a solid whose path turns back through the plane of its profile would be the union of the pieces between the turns, whose side Surfaces are not regular where the tangent of the path lies in that of the profile; a sheet of curves in no plane, or along a path in no plane that runs along their plane, needs a proof that the tangents of the two curves never run along each other.

## History

- 11-22: mitre between straight pieces, `MID_CAP_EDGE` in the translator, the rule J for oblique profiles and rotations about axes outside the plane, start at the nearest end of a path off the profile. After that paths of several sketches with one normal per piece and sweep surfaces for edges without an analytic surface of revolution. Measurement on the 70 parts whose first reason was a sweep or its path: see commit messages.
- 12-09: the spine (principle 6): a rational NURBS curve by its higher derivatives from the quotient rule, a Curve on a Surface without them by its fit with its ends held, for the sweep of a profile and of a SubD cage alike (row 1 of [fwpart-compatibility.md](fwpart-compatibility.md)). Part tests under `kernel/parts/sweep/`: a tube along an Edge of an offset sheet and one along the hyperbola where the cones of a drafted extrusion meet.
- 12-26: a reference that changes along the spine (section 7), the check of the sections (section 8), and with both the end of the limit of a right angle for the tangents of a spline. The times of the feature for a square of side 2 along a spline through 5, 20 and 100 points (median of nine, a machine at work):

  | Spline | before | after |
  |---|---|---|
  | gentle, one reference: a wave along a line | 13, 35 and 183 ms | 13, 39 and 170 ms, the same volumes to the last digit |
  | a spiral of a fifth of a turn per point, one reference after the other | refused (`UnsupportedPath`) | 24, 77 and 572 ms |

  Three things decided the cost of the check. Asking the Surfaces of two parts that lie beside each other along the path costs most, so the sections are asked first. The proof that a section lies between two parts first compared bounds of J with the way of the points; it needed ever shorter parts the nearer the profile came to the centre of a bend, refused bends into which the profile fitted with a hundredth to spare and took up to 48 s for one. The side to which the path runs from the plane of the section needs no such bound. And whether a straight edge folds is told by its ends (rule 3), where the search took up to 19 s for a square with a side near the centre of a sharp bend.
- 12-27: a profile that keeps its direction (section 9). Measured on the front of class A of that section, two walls of 76.93 and 130.45 mm, at 32 places of each of the 12 inner Edges: a gap of at most 1.1 · 10⁻¹⁴ mm, an angle of at most 3.1 · 10⁻¹⁵ rad and curvatures that differ by at most 8.8 · 10⁻¹² 1/mm. Built from two lofts with guides and a knit, the same front measured curvatures within 5 · 10⁻⁹ 1/mm. The block behind the front has 618318.49955057 mm³, its area times the height of 62 mm to the last digits. The outlines drawn by hand at z = 25.9 and z = 62 for those lofts are the outline on the ground moved by the path, exactly.
