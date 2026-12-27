# Surface Sketch: sketching on Faces that are not planar

**Status:** signed off by the user (2026-12-04), after two revisions of the proposal of 2026-12-03; revised the same day after a review, with the user's decisions on developments that do not fit, on a flat that lies over itself and on poles. Signed off again the same day after a second review, whose possible problems are in [surface-sketch-possible-problems.md](surface-sketch-possible-problems.md) and are solved during development by the maintainer, in the steps named there. The differential geometry is to be checked by mathematicians (Open points). Revised on 2026-12-05 with the user's decision on Faces of double curvature joined to developable ones (section 2, History). Built in steps 1 to 8 (2026-12-04 to 2026-12-05); the possible problems are solved, and their rules are written into the sections below (History). Revised on 2026-12-05, after the reports on speed, with the user's decisions on the flat of a torus and on the accuracy of the least strain (section 2, History).

This document specifies the Surface Sketch:

- a sketch that lies on one Face that is not planar, or on several Faces joined tangentially;
- the flattening that carries the sketch onto those Faces, and the Faces it refuses;
- how the sketch measures on them and remembers where it lies;
- how it goes around Faces that close around the part;
- what its curves become, what a Body takes from it (Split Line, Extrude, paths and guides), and what the user sees while drawing.

The sketch itself is the planar sketch of `pm-sketch`. What a sketch takes from objects outside it is in [sketch-outside.md](sketch-outside.md), the 3D sketch is in [space-curves.md](space-curves.md), and the features that work with sheets are in [surface-features.md](surface-features.md).

## Goal

1. **Opening.** A right click on a Face that is not planar offers **Surface Sketch**. The sketch lies on that Face and on any Faces joined to it tangentially (G1) that the user adds. The user draws with every tool of a planar sketch (lines, arcs, circles, ellipses, splines, slots, polygons, texts) and with every relation and dimension. A dimension shows and holds the length on the Faces.
2. **Unwrap and Wrap.** The button **Unwrap** shows the Faces flattened, with x along u at the origin and y roughly along v, and the sketch on them as a planar sketch. **Wrap** shows them in 3D again. Both buttons change the view with an animation. Every Face that can be unrolled (planes, cylinders, cones) keeps its true lengths; only the others are distorted, as little as possible.
3. **Exact curves.** What is drawn becomes exact Curves on the Faces. A line along a cylinder becomes a line and a line around it a circle; on a planar Face every entity stays what it is. A spline appears only where no exact Curve exists.
4. **Going around.** Where the Faces go around by themselves (a cylinder, a cone, a ring of Faces), the sketch goes around them as often as the user draws it around. In 3D, that number follows from the way the pointer ran around the Faces. In 2D, copies of the Faces lie beside each other, the main one drawn differently from the others.
5. **Following changes.** When the Faces change (a radius, a refitted Surface, an added Face), the sketch stays where it was on them and solves again.
6. **The user always sees what they are doing:** which Faces they draw on, where a curve lands on the Faces, and where lengths in the flat are not lengths on the Faces.
7. **Uses.** A Body takes what is drawn. **Split Line** splits the Faces along the curves. **Extrude** raises (Add) or sinks (Remove) regions by a depth along the normals of the Faces. A sweep and a loft take the curves as paths and guides, and Convert and Pierce take them as Curves.
8. **Refusal with a reason.** Faces that cannot be laid flat by these rules are refused: developable Faces that cannot keep their true lengths together, a flat that would lie over itself, a point where a Surface is not smooth. The sketch is then not created, and the message says why and what to do.

## Principle

### 1. A Surface Sketch is a planar sketch on the flattening of its Faces

The sketch keeps its kind. It is planar (`SketchSpace::Planar`): its unknowns are two coordinates per point in its plane, and it keeps the same entities, tools, relations, derivations, solver, analysis and file. Two things are new: it measures lengths on its Faces (section 5), and it remembers where its points lie on them (section 6).

A planar sketch lies on a plane by an affine map, its `Frame`. A Surface Sketch lies on its Faces by their **flattening** Φ: for each Face f, a map Φ_f from the parameter plane of its Surface S_f onto the plane of the sketch, (u, v) ↦ (x, y), with the inverse Ψ_f. Together these maps lay the Faces out in the plane as one piece (section 3), repeated where the Faces go around (section 4). A point (x, y) of the sketch lies on the Face f under it, at S_f(Ψ_f(x, y)).

Φ is a map of the Faces; Φ_f is only its expression in the parameters of S_f. At a pole, where a whole parameter line of S_f is one point, Φ_f is constant along that line, and Ψ_f gives the pole with any u. What Φ must be (smooth, one-to-one) it must be as a map of the Faces (section 2).

Consequences:

- **The sketch works in the flat.** The sketch draws, snaps and solves in the flat. A line is straight there, an arc is circular, and the planar entities keep their kinds.
- **Images lie exactly on the Faces.** The **image** of an entity is, on each Face it crosses, the Curve on S_f over the PCurve Ψ_f ∘ c, analytic wherever it is one (section 8). These pieces form a chain, split at the Edges the entity crosses and at the poles it runs through. Each piece lies exactly on its Surface, however accurately Φ is computed.
- **Where an image crosses an Edge is decided once, on the Edge.** A crossing of an Edge, whether a join or the boundary of the Faces, is a point on that Edge: its parameter along the Edge, the same for both sides of a join. Both pieces that meet there end at that point, so the chain is closed on the Faces however closely Φ_f and Φ_g, or Φ_f and a fitted boundary curve, agree in the flat. The first and the last piece of a closed curve over one period meet at the ends of its range, which are one point like any other: a crossing there ends both. Crossings of an entity that lie nearer to each other along it than the sum of the tolerances of the two sides of a join are one crossing. A part of an entity that lies on the image of an Edge lies on that Edge.
- **Frame.** The frame of the sketch (`Sketch::frame`) is the tangent plane of the Faces at the origin of the sketch, the plane of the unwrapped view. Everything that places the sketch in the world asks the placement (section 14), never the frame alone.

**Not chosen:**

- **The parameters (u, v) as the unknowns.** A line in (u, v) is no line in the flat, its lengths would depend on the parameterization (radians around a cylinder, the knots of a NURBS Surface), and several Faces have no common (u, v). The parameters are the sketch's memory instead (section 6).
- **A 3D sketch with points on the Surface.** A line or an arc between two points of a curved Face leaves the Face.
- **A projection of a planar sketch along a direction.** It folds where the Faces turn away from the direction. It is the Projected Curve, a feature of its own ([project-curve.md](project-curve.md)).
- **The chart of the triangulation (`Chart`).** It is piecewise linear and would kink Curves at its nodes.

### 2. The flattening unrolls what can be unrolled and strains the rest as little as possible

**Rule: every Face that can be unrolled (a developable Surface: a plane, a cylinder, a cone, an extrusion, a developable NURBS Surface) is unrolled. Its flattening is its development, which keeps every length and angle on it, and the developable Faces are laid out rigidly: each is moved as a whole to meet its neighbours along their shared smooth Edges. The Faces that cannot be unrolled take the strain, as little as possible: Φ minimizes E(Φ) = Σ_f ∫∫_f tr(ε_f²) dA over them, under the joins of section 3 and the turns of section 4, over all maps, and on one torus over the maps that keep its meridians (below). They are laid flat only among themselves: a Face that cannot be unrolled joined to a developable one refuses the sketch (below).**

- ε_f = (g_f⁻¹ J_fᵀ J_f − I) / 2 is the Green–Lagrange strain: g_f is the first fundamental form of S_f, J_f the Jacobian of Φ_f, both in the parameters of a chart of the Face (below), and dA the element of area.
- tr(ε_f²) is the sum of the squares of the two principal strains. It does not depend on the parameterization; the sum of the squares of the entries of the matrix ε_f would.
- Each Face counts over itself (the region its Loops bound on its Surface), not over its parameter box: what lies outside the Face on its Surface does not shape the flat.

So E belongs to the Faces, not to their parameterization: it measures how much Faces made of a thin elastic sheet must stretch to lie flat.

True lengths therefore hold on every developable Face, and on the curves drawn there, which stay exact (section 8); where they cannot all hold, the sketch is refused (below). Only Faces of double curvature distort, and they are never joined to a developable Face.

**The origin fixes the flat's place in the plane.** E does not change when the flat is moved in its plane. The origin o, a place on the Faces (section 6), goes to (0, 0), and the direction of S_u at o goes to +x. At a pole, where S_u vanishes, the direction is the limit of S_u along the u of the origin, approached from the side of the Face (S_uv there, turned round where the Face lies below the pole in v). A place at a pole keeps its u (section 6), so this direction is carried with the origin as every place is. The sketch looks at the Faces from the side they face: y = n × x, with n the normal of the Face at o. So Φ_f keeps the orientation of (S_u, S_v) on a Face along its Surface and reverses it on a Face against it.

| Face | Φ_f | Lengths |
|---|---|---|
| a plane | a motion: the plane itself, x along u | true |
| a cylinder, radius r | x = r · (u − u₀), y = v − v₀ (y reversed on a Face against its Surface), then moved | true; Φ affine in (u, v) |
| a cone, half angle α, ρ(v) = r + v · sin α | polar about the image of the apex: radius ρ(v) / sin α (the distance from the apex along the generator), angle (u − u₀) · sin α; then moved | true |
| an extrusion, a developable NURBS Surface | its development, computed | true within the accuracy |
| a torus | by its meridians, in closed form (below); joined to a developable Face, the sketch is refused (below) | true along the meridians, changed along the parallels; the largest change is shown |
| every other Surface of double curvature, a sphere among them, and Faces on more than one torus | least strain, solved; joined to a developable Face, the sketch is refused (below) | changed; the largest change is shown |

**Rule: a Face is developable where its development, integrated over the Face from the place of its origin once along u then v and once along v then u, agrees on both paths within the linear resolution at every node inside the Face.** This holds for every kind of Surface. The development is isometric along its paths, so the length of every other path on the Face changes by at most that deviation. The closed forms of the table (the plane, the cylinder, the cone) are its special cases and are tested against it. So an offset of a cylinder, a fillet of variable radius along a straight spine (a patch of a cone) or a straight Surface beside a cylinder is developable by the same rule as an extrusion or a NURBS Surface, and a nearly developable Face is decided by the linear resolution, not by its kind: a bump on a NURBS Surface below the tolerance leaves it developable, one above makes it of double curvature.

Developable Faces joined along a smooth Edge meet exactly: each is moved as a whole to meet the other along their shared Edge. Both developments of the Edge agree, because it has the same length on both sides and, with the same tangent plane on both sides, the same geodesic curvature.

#### The developments must fit

**Rule: laid out rigidly, the developable Faces must fit the flat. The two developments of every Edge that joins them meet within the sum of their tolerances, and along every closed path through them the layout comes back to itself, or, once around a band, to its copy under R (section 4), with the same R for every such path. Where an Edge does not fit, the sketch is not created: `DevelopmentsDoNotFit`, naming its Faces. Where closed paths come back by motions that are not the powers of one R, two independent ways go around: `NoFlattening` (section 4).**

A closed path on developable Faces comes back moved: turned by the Gaussian curvature it encloses (Gauss–Bonnet), and in general shifted as well. Around a band it comes back moved by the motion its developments give. No strain of the Faces inside the path changes either, because the path itself is rigid. Developable Faces have no curvature and are joined only to each other (below), so two paths around the same way come back by the same motion: the motion belongs to the way, and paths that come back by different motions run around different ways, which section 4 decides. The message of `DevelopmentsDoNotFit` says that these Faces cannot be laid flat together with their true lengths, and that removing one Face of each named path from the Faces of the sketch lets the rest be laid flat.

| Developable Faces | Result |
|---|---|
| one Face, or Faces among which no closed path runs | fit |
| a plate around a drilled hole | fit: the plate comes back to itself |
| a plate around a round hole and the fillet into the hole, the bore not among the Faces | refused (below): the fillet into a round hole is a torus joined to the plate; the plate alone fits and comes back to itself |
| a ring around a band whose Faces all give the same motion: the sides and fillets of a rounded block (a translation by the length of the ring) | fit; they fix R |
| the top of a box with rounded corners, its fillets and the blends at its corners, without the sides | refused (below): the blends at the corners are of double curvature and joined to the fillets; the top with its fillets alone fits, as no closed path on developable Faces runs around a corner |
| the same with the sides and the fillets between them | `DevelopmentsDoNotFit`: the blends at the corners are refused (below); without them, the path around each corner comes back turned by a quarter turn, the curvature of the corner, so the ways around two corners go around by different motions: `NoFlattening` (section 4) |
| a stepped shaft: two cylinders of different radius, with fillets and a shoulder between them | `DevelopmentsDoNotFit`: the fillets at the shoulder are tori joined to the cylinders and the shoulder (below); the cylinders alone give translations by 2π·r₁ and 2π·r₂, the shoulder none |
| a boss on a plate, with the fillet at its base | `DevelopmentsDoNotFit`: the fillet at the base of a round boss is a torus joined to the plate and the boss (below); the plate alone comes back to itself, the boss moves by 2π·r |
| a cone and a cylinder joined by a fillet | `DevelopmentsDoNotFit`: the fillet between them is a torus joined to both (below); the cone gives a rotation, the cylinder a translation |

#### A Face of double curvature is not joined to a developable one

**Rule: a Face that cannot be unrolled must not be joined to a developable Face. Where a Face of the sketch that cannot be unrolled and a developable one share a smooth Edge, the sketch is not created: `DevelopmentsDoNotFit`, naming the two Faces of every such Edge.**

The developable Face keeps its lengths and is laid out rigidly, and the flat is C1 across every join (section 3). The strain energy E has only the first derivatives of Φ, so along a join with a rigid Face both the points of the Edge and the derivatives across it would be fixed, one condition more than a least E can meet: E has no least there, only a lower bound that the maps reach with a layer along the join as thin as their spans, and the refinement of the accuracy (below) does not converge. Measured on a quarter disc with the torus that rounds its rim: the change of the map only halved with each refinement. Between two Faces of double curvature the same continuity is what the least E gives by itself.

So a fillet of double curvature (the round of a circular Edge, a blend at a corner) lies flat in a sketch of its own, or with other Faces of double curvature, but not with the plate, the cylinder or the cone beside it. The message is that of `DevelopmentsDoNotFit`: removing one Face of each outlined pair lets the rest be laid flat.

#### The flattening is a map of the Faces on a smooth cover

**Rule: every point of the Faces, their boundary included, lies in a chart in which its Surface is regular (a smooth parameterization of a piece of it with S_u × S_v ≠ 0). Away from the poles, the parameters of the Surface are such a chart. A pole where the Surface is smooth gets a chart of its own around it, in which it is an ordinary point. Where a Face reaches a point at which its Surface has no such chart, the sketch is not created: `NoSmoothCover`, naming the Face and the point.**

A pole is smooth where the Surface has one tangent plane there: its normals, approached from every direction, agree within the angular resolution. The message says that the Surface has a tip there, and that the sketch can lie on Faces that stay clear of it.

| Pole | Result |
|---|---|
| the pole of a sphere; of a revolved Surface whose profile meets the axis at a right angle; a side of a NURBS patch contracted to a point with one tangent plane | an ordinary point, in a chart around it |
| the apex of a cone; a pole of a spindle torus; a side of a NURBS patch contracted to a tip or a crease | `NoSmoothCover` for a Face that reaches it |
| a pole that lies on the Surface but outside every Face of the sketch | nothing: the Faces count over themselves |

#### A torus is laid flat by its meridians

**Rule: where the Faces of double curvature joined to each other lie on one torus, their flat is not solved but given in closed form. Every meridian keeps its length and goes straight; the parallels become concentric circles about one point, or parallel straight lines. Of these maps it is the one of least E over the Faces, and where the way the Faces close allows only one kind of them, that kind.**

With s = r · (v − v_ref) the length along a meridian from a reference parallel (r the radius of the tube) and θ the angle about the axis, such a map gives every parallel the length ρ₀ + κ s per radian of θ, where the torus gives it ρ(s) = |R + r cos v|. For κ = 0 it is the strip (x, y) = (ρ₀ θ, s). Otherwise it is the sector about a point at the distance ρ₀ / κ from the reference parallel: radius ρ₀ / κ + s, angle κ θ. The only strain is along the parallels, λ = (ρ₀ + κ s) / ρ(s), so E(ρ₀, κ) = Σ ∫∫ ((λ² − 1) / 2)² dA is an integral along the meridian over the width of the Faces, minimized over the two numbers. The same rule gives the developments of a cylinder (κ = 0), a cone (κ = sin α) and a plane (κ = 1), with E = 0.

The axis of a torus is part of its shape, so these maps depend on the shape alone, and E belongs to the Faces as everywhere. A sphere has no axis of its own: its axis is only how it is parametrized, and a flat by its meridians would lay one cap as a disc and another of the same shape as a stretched sector. So a sphere is solved like every other Surface.

| Faces on one torus | κ, ρ₀ | Flat |
|---|---|---|
| no way around | both of least E | a strip or a sector |
| around the axis (a ring) | both of least E | turns side by side (κ = 0) or turns about the point, R by 2π κ |
| around the tube | κ = 0, ρ₀ of least E | a strip that repeats every 2π r along the meridians |
| closed twice (a whole torus), or without a boundary | – | `NoFlattening`, as before |
| a Face that reaches a pole of a spindle torus | – | `NoSmoothCover`, as before |
| where ρ₀ + κ s ≤ 0 on a Face | – | `FlatteningFolds` |

Where the joined Faces lie on more than one torus, or on any other Surface of double curvature, their flat is solved (least strain over all maps). The proof that the flat is one-to-one (section 4) is the same for both.

Measured on a torus face of R = 65.2 and r = 34.1 over 164° about the axis and 257° about the tube: the largest change of lengths is 48 % against 45 % with the solved least strain (E 1.9 times as large). The solve failed there after 61 s; the closed form takes microseconds.

#### What the method must deliver

The method itself is an implementation idea (below). Whatever it is, it must deliver:

- **Smoothness:** Φ is smooth on every Face in the charts of its cover: C2 where the Surface is, and at least C1 at a smooth pole. It is C1 across joins.
- **Proven one-to-one:** no point of the flat lies on two places of the Faces (section 4). The method proves it. A fold is refused with `FlatteningFolds`, an overlap with `FlatteningOverlaps`.
- **Accuracy:** the development where it has no closed form is refined until the map changes by less than the linear resolution anywhere over the Faces, since the lengths on it are true. The solved least strain is refined until its map changes by less than a thousandth of the size of the flat (the diagonal of the box of its start) anywhere over the Faces, about a pixel of a view that shows the whole flat. Its accuracy decides only the shape of the flat: lengths are measured on the Faces (section 5) and images lie exactly on them (section 1), whatever the map.
- **Joins:** the two sides of a join meet in the flat within the sum of their tolerances: two developments within the linear resolution each, the least strain within a tenth of it. Where a curve crosses a join, its image does not depend on this mismatch: the crossing is decided on the Edge (section 1).
- **Determinism and speed:** the result is deterministic, and Ψ is cheap enough to map the moved curves at every step of a drag.

The closed forms of the developable Surfaces are what the computed development and the least strain give on those Surfaces. They are tested against the general computation within its accuracy. The closed form of a torus is a flat of its own, the least strain over the maps that keep the meridians; on a cylinder and a cone the same rule gives their developments.

### 3. Several Faces are joined along their smooth Edges

**Rule: the Faces of a Surface Sketch are laid out in the flat as the one surface they form. Two Faces are joined along every Edge they share that is smooth (G1), and the flattening continues across that Edge with its first derivatives (C1). An Edge they share that is sharp joins nothing: it is a boundary of the flat on both sides. A smooth Edge between a developable Face and one of double curvature refuses the sketch (section 2).** An Edge is smooth as the kernel decides it elsewhere: by its stored flag (`Edge::is_smooth`), or otherwise by the normals along it, as Offset Surface and Thicken decide it. The Faces must be connected through smooth Edges.

So a curve drawn across a smooth Edge continues on the next Face, tangent on the Faces where it is tangent in the flat.

| Faces | Result |
|---|---|
| one Face | section 2 |
| Faces connected through smooth Edges (a plane, a fillet and a cylinder; the pieces of a split Face) | one flat |
| two Faces of the set that also share a sharp Edge | joined along the smooth Edges; the sharp Edge is a boundary on both sides. Its two sides are laid out apart: a gap between them lies beyond the Faces; where they overlap, `FlatteningOverlaps` (section 4) |
| a Face that meets the others only at sharp Edges or at a Vertex, or that belongs to another Body | refused: `NotTangent`, naming the Face |
| planar Faces among them | as every other developable Face; a set of planar Faces alone is a valid Surface Sketch, although the UI offers Surface Sketch only on Faces that are not planar |
| a Face of the set lost upstream | `FeatureError::Reference` |
| a Face of the set split upstream | all of its pieces belong to the set: they are joined along the split, which lies on one Surface and is smooth |
| a Face of the set that a cut upstream parts in two that no longer touch | the sketch goes on, on the part that keeps the name of the Face; the other is a new Face to the naming. An Edge in pieces on both goes on in those on the part the sketch has; what lies on the other part alone is refused with its name (`NotOnFaces`) |

### 4. Holes and bands: where the sketch goes around

A periodic Surface can carry the PCurves of a hole a whole period away from the outer Loop. Before flattening a Face with several Loops, use the same parameter layout as the Face mesh. Translate every Lane of a Loop by its common shift in that layout. Keep the Edge parameter range, direction and join indices. The winding check then measures the boundary of the actual patch. In a winding direction with no preferred copy the layout leaves the shift at zero.

The automatic boundary, Convert of an Edge or a Vertex, and the Curve on the Faces retained by a conversion all use these same PCurves. The topology keeps its original PCurves. The placement computes the layout once per periodic Face with multiple Loops and stores the translated curves in the patch. Finding a converted Lane by its Loop and position takes time linear in the number of Loops plus the length of its Loop.

The Faces, joined along their smooth Edges, form one surface D. A way around D is a **hole** or a **band**.

**Rule: a way around comes back as a hole where going around it moves the flat by the identity, and goes around as a band otherwise: going around once moves the flat by a motion R of the plane. Where developable Faces go around it, their developments fix R (section 2); otherwise the least strain finds R together with Φ, as the least E lays the Faces out, so that a band of a sphere lies flat as a strip or a sector rather than as an annulus. Only where a Face of double curvature reaches a smooth pole that closes it (a cap) does its way around come back by a whole turn about the image of the pole, as a hole. Where R is the identity, every turn is the main turn, and the flat is one piece, as around a hole.**

Measured on a sphere of radius 10, the largest change of lengths with the way laid out as a hole (an annulus) and with R from the least E: a band of ±10° about the equator 18 % against 1 % (a strip); bands of ±30° and of 0° to 30° no annulus against 9.7 % and 2.4 % (a sector); a band of 40° to 60° 6.5 % against 1.1 %; a dome with a vent of 0.15 or 0.5 rad no annulus against 19.8 % and 6 % (sectors). So a dome lies flat as a disc without a vent and as a sector of least strain with one.

Around a band, the flat is therefore not one image of the Faces but a row of them: the **main turn** and its copies under R^k, the **turns** k = …, −1, 0, 1, …, each of them the Faces once more. A point of the plane on turn k lies on the Faces where the point R^−k(x, y) of the main turn lies. A pole where the Surface is smooth (the pole of a sphere, or of a revolved NURBS Surface) is an ordinary point of D (section 2). The apex of a cone is a corner, so a cone does not close smoothly over its apex: a Face around a frustum of a cone is a band, and a Face that reaches the apex has no smooth cover there.

| Faces | Way around | Flat |
|---|---|---|
| a piece of a Surface, Faces joined without a ring, a cap of a sphere over its pole | none | one piece |
| a plate with a drilled hole; a dome with a vent away from its pole; a NURBS Surface with a cut-out | a hole | one piece |
| a band of a sphere between two parallels; a dome with a vent at its pole | a band whose R the least strain finds | turns: a strip beside itself about the equator, sectors about a point elsewhere |
| a plate around a hole with the fillet into the hole, the bore not among the Faces | – | refused where the fillet is of double curvature (section 2) |
| a Face around a cylinder; a ring of Faces that unrolls into a strip (the sides and fillets of a rounded block) | a band | turns side by side, shifted by R without end |
| a Face around a frustum of a cone; a ring of a torus; a NURBS tube | a band | turns about a point c (on a cone, by 2π · sin α about the image of its apex), out to half a revolution on each side of the origin; beyond lies the **cut**, the ray from c opposite the origin |
| any number of holes together with at most one band | as above | as above |
| a Face that reaches the apex of a cone or a pole of a spindle torus | – | `NoSmoothCover` (section 2) |
| two independent ways that go around (a T of tubes), a handle (a whole torus, a torus with a hole), closed with no boundary (a whole sphere), or a ring of a sheet without two sides (a Möbius strip: going around would reflect the flat) | – | `NoFlattening`: no row of copies under one motion lays it out in a plane (below) |

#### At most one way around goes around

**Rule: the Faces lie flat with at most one independent way around that goes around. D has genus g and b boundary Loops, counted from the Euler characteristic of the Faces, their Loops and the Edges that join them (a Face on a Surface closed in both directions whose Loops all bound holes, such as a torus with a hole cut in it, closes over a handle), and 2g + b − 1 independent ways around. A way around a handle is the rim of nothing, so a handle gives two ways that go around: where g ≥ 1 the sketch is not created, `NoFlattening`, decided before anything is laid out. Without a handle (g = 0), every way around runs around boundary Loops; it comes back as a hole where its motion is the identity, and goes around otherwise. Where two independent ways go around, the sketch is not created: `NoFlattening`, naming the Faces of the ways.**

Which ways go around shows on the boundary Loops of D: going around a boundary Loop moves the flat by a power of R, the sum over the Edges and the seams it passes of the powers of R across them, and these powers add up to zero, because the boundary Loops together bound D. One band with holes has two boundary Loops that go around, by R and by R⁻¹; every other comes back. **More than two boundary Loops that go around, or a way whose motion is no power of R, are two independent ways that go around.**

On developable Faces the motion of a way is that of the developments along any path around it (section 2): a way whose motion is neither the identity nor a power of the R of the first way that goes around runs around another way, which goes around as well. On Faces of double curvature the least strain finds R for the first way that goes around and holds every other to a power of it: R once around a Face that winds, the power that fits best at the start across a join that closes a ring of Faces. Where these powers make more than two boundary Loops go around, the sketch is refused before the solve; where a join that closes a ring cannot hold with its power, after it.

| Faces | g, b | Result |
|---|---|---|
| a plate with holes; a NURBS Face with cut-outs | 0, 1 + holes | one piece |
| a band (around a cylinder, a frustum of a cone, a ring of a torus, a band of a sphere), with holes | 0, 2 + holes | one band |
| the top of a box, its fillets and its sides, without the blends at its corners | 0, 5 | `NoFlattening`: the ways around two corners come back turned about different points |
| a T of tubes of double curvature | 0, 3 | `NoFlattening`: held to R, each tube's free rim goes around, three boundary Loops |
| a torus with a hole cut in it; Faces around a handle | ≥ 1 | `NoFlattening`, before anything is laid out |
| a whole torus, a whole sphere | b = 0 | `NoFlattening`: closed, no boundary |
| a Möbius strip | – | `NoFlattening`: going around reflects the flat |

A T of cylinders is joined by Faces of double curvature, which section 2 refuses beside developable Faces.

**Rule: the main turn is the flat of every Face once, centred on the origin. Every point of the flat lies a number of turns along R from the origin, its turn coordinate: along a translation its distance along R over the length of R, about a point its angle about the centre, continued from the origin, over the angle of R. The copy of a point under R lies one turn farther. The main turn holds the points within half a turn of the origin, turn k those k turns on.**

The **ends** of the main turn are straight in the flat: the two lines across R half its length on either side of the origin, or the two rays from the centre half the angle of R on either side of the origin. They run through the Faces wherever these lie. Where the Surface of a Face closes (its seam), or where a ring of Faces meets itself, plays no part: moving a seam or a join upstream changes the turn of no point, and the turn a place keeps (section 6) means the same before and after. The mapping is the same on every turn.

**R runs the way around that sets out from the origin towards +x**, along S_u (towards +y where it sets out across x). About a point, that is the sense of the angle by which the way turns, followed along the way. The motion alone does not tell it: a turn of a cone that leans by more than 30° from its axis is wider than half a revolution of the flat, and its motion is the same as that of the shorter way round. So turn 1 stays on the same side when a cone becomes flatter.

**Turns about a point overlap.** Copies turned about c overlap one another after a full revolution, so a point on the far side of c would lie on two turns. The flat therefore reaches half a revolution to each side of the origin: its **cut** is the ray from c opposite the origin, and beyond the cut a point lies on no turn (section 9). The main turn spans less than a revolution (a wider one lies over itself, below), so it lies within the reach. A curve that winds farther around c than that, such as a spiral around the apex of a cone, has no place in a plane; a helix on a cone is the Helix feature.

**The cut belongs to the flat from both of its sides.** What comes to it from the left ends at one place of the Faces, what comes from the right at another, since the turns go no whole number of times into a revolution. So two entities that meet in a point on the cut meet on the Faces where they come to it from the same side and not where they come from both, and an entity that crosses the cut is split there. An entity that runs along it lies on one side, the one the turn of its middle tells, with both of its ends on that side.

**The place of a point is the one that reaches it.** A point p of the plane lies on the Faces where a point q of the main turn, carried by R^k onto p, lies on a Face, and its turn is k. Where R turns by more than half a revolution, R^k carries points of the main turn onto p for more than one k; of these, p has the place whose copy lies within the reach, and none where no copy does. So a point within the reach has at most one place.

An entity is split where it crosses an end of the main turn or the cut inside its range; an end of the entity that lies on them is no crossing. An Edge is laid onto the turn on which its middle lies, the same for the boundary of the Faces (section 9) and for an Edge converted into the sketch (section 10), so that both lie on each other.

**What the sketch has already stays on the turn nearest to where the sketch has it.** When the model moves the middle of an Edge across an end of the main turn, the Edge would jump by a whole turn, and what hangs on it would stay behind or be torn along: a slot opposite the origin does so at the smallest change. So a source of which the sketch has something goes onto the copy whose turn coordinate is nearest to that of what the sketch has, as a place is carried (section 6). This holds for the boundary, for Convert and for an offset alike, and for a second derivation of an Edge the sketch has already.

| The source | Its turn |
|---|---|
| the derivation yielded one thing from it before | the turn nearest to that thing; an offset by more than half a turn stays where it is |
| new for this derivation, but the sketch has its image | the turn nearest to the image |
| a piece of an Edge that was whole before, or the same Edge under a new name | the turn nearest to the Edge as it was |
| one of several Edges that were one before, all under the name of that one or a new one | the turn nearest to the Edge as it was for the one the sketch goes on in: the one called as before, else the nearest; the others the main turn, by their middle |
| the sketch knows nothing of it | the main turn, by its middle |
| the sketch has several things of it, or it gives several (an Edge that bounds the flat on both its sides, an image split at the cut) | the main turn, by its middle |
| two copies are equally near, within the linear resolution (the middle of a rim that is cut open opposite of it) | the one farther along R, whichever way the rounding goes |
| the nearest copy lies beyond the reach | the main turn, by its middle |

The turn follows from the stored sketch and the model alone. A sketch is not replaced by its regeneration, so the stored one is that of the last edit, in the session and in the file alike: a file that is opened and rebuilt gives the sketch of the session that wrote it. Only the names of what the sketch has taken follow the model with every regeneration ([sketch-outside.md](sketch-outside.md)), and no turn may depend on whether they already did: therefore of several Edges that were one only the one that keeps the object, and with it the name, has its turn from it.

**Terms.** A **turn** is a copy of the Faces under R^k; a **revolution** is the angle 2π about c; the main turn has two **ends**; the **cut** is the ray beyond the reach of turns about a point; an entity is **split** where it meets another, its copy, an Edge, an end or the cut.

#### The flat does not lie over itself

**Rule: within the reach of the flat (every turn of a band, out to the cut about a point), no point of the plane lies on two places of the Faces. Where the flat would lie over itself, the sketch is not created: `FlatteningOverlaps`, naming the Faces that come to lie over each other.**

A flat that is not one-to-one would make every rule that reads a place from a point of the plane ambiguous: the Face under a point (section 1), Ψ, picking, where two curves meet (section 7), and the turn of a point. Folds, where Φ reverses its orientation in the small, are the same failure; they come from Faces curved too strongly for the least strain (`FlatteningFolds`).

| Faces | Result |
|---|---|
| a strip that curls in the flat by more than a full revolution: the flight of a screw conveyor or the flank of a thread over more than about one revolution of the screw (its outer edge is longer than its inner one, so each revolution curls nearly once around) | `FlatteningOverlaps` |
| a band about a point whose main turn itself spans more than a full revolution about it | `FlatteningOverlaps` |
| a band whose copies under R reach into each other (a wide band that curves in the flat by more than its turns lie apart) | `FlatteningOverlaps` |
| two Faces of the set whose sides of a shared sharp Edge overlap in the flat (section 3) | `FlatteningOverlaps` |
| Faces curved so strongly that the least strain folds them | `FlatteningFolds` |

**What proves it:** the determinant of Φ is positive in every chart, and the images of the boundary of the main turn and of its copies within the reach (the boundary curves of section 9), oriented as boundaries of the Faces, wind at most once around every point of the plane. With a positive determinant, the number of places of the Faces over a point of the plane is that winding number. The message of `FlatteningOverlaps` says that the Faces wind over themselves when laid flat, and that fewer Faces, winding less than once, can be laid flat. The message of `FlatteningFolds` says that the Faces are curved too strongly to be laid flat together, and that fewer Faces can be.

#### Inverting a grid at a pole

At a collapsed rim the image moves negligibly along one axis of the grid. A rounding error in the corresponding derivative can turn a step of Newton into millions of turns. Use the same error budget for a step as for reaching the requested point, one tenth of the fitting accuracy.

For Jacobian columns a and b, grid spans U and V, and positional target ε, the inverse maps a displacement of size ε into at most ε |b| / |det| along u and ε |a| / |det| along v. A step is unresolved if the sum of those bounds in units of their grid spans reaches one. Compare the determinant before division.

| At a trial point | Action |
|---|---|
| The image reaches the target | Return its parameters, including at a pole. |
| The inverse step is unresolved | End this attempt. After the first attempt restart at the nearest node that reaches the target or has a resolved inverse. A whole row can collapse at a pole, so the closest node in space may be unable to take even one step. |
| Both coordinates are resolved | Take the Newton step and project it onto the nonperiodic bounds. |

The image and both columns share the cell evaluation and the motion across periods. This takes constant storage and one evaluation per iteration. The second start costs a linear scan of the grid nodes.

#### Repeated queries during length integration

Every sample needs a winding test. Split each polyline into runs monotone across the winding ray. For each run spanning the ray coordinate, binary search finds the only segment that can cross it. The half open endpoint rule is the same at plateaus and at ordinary vertices. For n vertices and r runs, building the runs takes linear time and 32 bytes per run on a 64-bit target. A query takes O(r + Σ log m) for the lengths m of the runs spanning its coordinate, at worst linear. Periodic copies reuse the runs.

Beyond a patch, the nearest boundary point controls both the fade of the metric and its derivative. Index the laid out segments of the patch and any adjacent turns in a box tree, preserving turn, Loop and segment order for equal distances. With n segments including copies, construction takes O(n log n), storage 32 bytes for each pair of endpoints plus the box tree. The nearest search visits only boxes that can still tie or improve the current bound. Both queries use constant extra space and allocate nothing per sample.

### 5. The sketch measures lengths on its Faces

The convergence target follows the precision of the measurements. The acceptance limit remains the constraint resolution in every case.

| Equations in the Sketch | Solver target |
|---|---|
| Flat metric, including developable Faces | Standard constraint target |
| Strained Faces with only incidence, direction or other equations in the flat | Standard constraint target |
| At least one distance, length or radius measured in the metric of the Faces | Twice the integration accuracy |

Each side of an equality can change its integration intervals independently. At a difference below the combined error budget, a further adjustment toward the initial shape can change those intervals and reverse the apparent improvement. Stopping within this budget also limits the corrections made while moving a free solution toward its anchor. The check for a measured equation is a single pass through the rows before iteration. The metric and its derivatives at the integration points are unchanged.

**Rule: what holds a length holds the length on the Faces, and a dimension shows that length.** A length is measured along the segment or the curve that a planar sketch measures, in the **metric of the sketch**: on the Faces their own, so that the length there is the length of the image; beyond them (outside the Faces, over a hole, beyond the cut, between the two sides of a sharp Edge) the flat's own, reached continuously. Every other relation is a condition in the flat:

- incidence: coincident, on a curve, concentric, tangent, G2, G3, midpoint;
- the directions of the flat: horizontal, vertical, parallel, perpendicular, collinear, symmetric;
- angles.

On a curved Face an angle exists only where two curves meet, and directions at different places cannot be compared; the flat gives every direction a meaning. Where the Faces are developable, an angle in the flat is the angle on the Faces at every point where the curves meet.

**Angles on strained Faces stay in the flat, and the user sees how much the flat changes them.** Where two curves meet on a Face that the flat strains, their angle in the flat is what the relations hold, not their angle on the Face. At a place where Φ stretches by the principal factors λ₁ ≥ λ₂, it changes the angle between two directions by at most 2 · arcsin((λ₁ − λ₂) / (λ₁ + λ₂)), taken by a pair at ±45° to the principal directions. The largest such change over the Faces is shown beside the largest change of lengths, and the strain tint shows it per place (section 13).

A segment that leaves the Faces still has a length, during a solve and after the Faces shrank (section 6): the metric of the sketch is defined over the whole plane, and the length is continuous in the ends of the segment.

**Beyond the Faces, the metric of the Face fades into the flat's own.** A point beyond the Faces takes the metric of the Face that the flat places it on (the nearest, its map continued beyond its boundary), faded into the flat's own over a band beside the boundary: g = w · g_f + (1 − w) · I, w falling from 1 on the boundary to 0 across the band as 1 − (3t² − 2t³), t the distance from the boundary over the width of the band. The band is half as wide as the margin by which the map of a Face reaches beyond it, so the map is defined over the whole band. The metric is therefore continuous across the boundary of the Faces, and a length is differentiable in the ends of what it measures also where an end lies on the boundary, as a point snapped onto an Edge or a Vertex does. On developable Faces g_f is the flat's own, and the band changes nothing. Where the Face a point is placed on changes beyond the Faces (where the bands of two Faces meet), the metric changes by the difference of their continuations, which vanishes where they join smoothly.

| Relation or dimension | The length, in the metric of the sketch |
|---|---|
| length of a line, an arc or a spline | its length |
| distance of two points | the length of the segment between them in the flat |
| distance of a point from a line, distance of two lines | the length of the segment across the line in the flat |
| distance in x or in y | the length of the segment along x or y in the flat, from the one point to the line through the other |
| radius, diameter | the length of the circle or the arc, divided by its angle in the flat (by half of it for the diameter) |
| Equal length, Equal radius | the lengths above, equal |

On developable Faces the metric of the sketch is the flat's own everywhere, so the equations of the planar sketch hold unchanged. That is the special case, tested against the general one. Elsewhere, the residual is the length integrated along the segment or the curve in the metric of the sketch, split where it crosses the boundary of the Faces.

### 6. The sketch remembers where its points lie on the Faces

**Rule: after every solve, the sketch keeps the place of every point on its Faces: the Face, the parameters on its Surface, and the turn. When the Faces change (a radius, a refitted Surface, a Face added or removed), every place is carried to the new Faces and flattened by the new Φ onto the new main turn. Of that point and its copies on the other turns, the one whose turn coordinate (section 4) is nearest to that of the point in the old flat is taken. The result is the start value of the solve. Then the constraints decide; what they leave free stays where it was on the Faces.**

In formulas: with p the point's last position in the flat, c = coordinate_old(p) says how many turns it lay from the origin. The new place gives the point q′ on the new main turn; the start value is R_new^k(q′) with the whole number k nearest c − coordinate_new(q′). The distance is counted in turns and not in lengths: on a cylinder that becomes much narrower, the copy nearest in mm would be one a turn or more away. The rule needs R_old and the last positions, nothing else, so a file that keeps these (section 14) opens to the same sketch as the session that wrote it.

- A free point stays at its angle on a cylinder whose radius changes. A ring closed across one turn stays closed, because R changes with the Faces. A curve keeps the number of turns it runs around, also when a seam moves upstream, a Face is added to the ring or the origin moves.
- A dimensioned length keeps its length on the Faces, because a dimension holds the length on them (section 5).
- While the Faces do not change, the flat coordinates of the last solve are the start values, as in every planar sketch.

**Carrying a place:** a parameter keeps its value along a direction in which its Surface is periodic or unbounded (the angle and the height of a cylinder, a cone, a sphere or a torus), and its share of the range along a bounded one (a NURBS Surface, whose parameters change with its knots and keep their share). The share is taken where the Surface, old and new, defines its parameters over a bounded range of its data along a direction that does not close around; elsewhere the value.

**The contract it relies on:** a Surface that an upstream change regenerates keeps the origin and the direction of its parameters where the geometry keeps them. The Surfaces of an extrusion state it: the cylinder and the cone of an extruded circle take the frame of the circle, and the plane of an extruded line lies at the middle of its Edge. A refitted NURBS Surface keeps the share of its knots. A Surface is never reversed: a Face that turns over keeps its Surface and changes its facing, so its parameters stay. So a wider extruded circle keeps the angle, the height and the turn of every point, a wider round keeps the share across it and the place along it, and the wall of a pocket keeps its angle and height when the pocket widens. A place at a pole is the pole, and stays the pole. A place on a Face that was split upstream lies on the piece that contains its parameters. A place that lies beyond the new Faces is still a start value; if its point stays beyond the Faces after the solve, its entities have no image there (section 9).

**What the sketch has taken from the model is carried as well**, although its derivation puts it where the model has it now: the points of the boundary, of converted Edges and of offsets keep their places as the points of the user do. An Arc goes with the three points on it, a curve its points do not define with its ends. So all of the sketch lies in one flat at every moment, also where a derivation fails: such a sketch can be opened, edited, stored and opened again, and still knows on which side of an Edge a point lies.

**What another point leads is not carried by itself.** The step of a pattern goes with its start and keeps its direction and its length, and the shoulder of a conic goes with the ends and the apex, so that the conic stays as full. A copy on another turn and an instance of a pattern go with their original, and before the shoulders do, as one may be an end or the apex of a conic. Carried by itself, the shoulder would change the fullness wherever the flat does not change alike in all of the triangle: on a cone that became wider, or where one end lies on another wall than the rest.

**The sides are those of the last solve.** The solve that follows takes from the sketch as it was solved, in the flat of the Faces as they were, on which side of a line a point lies, in which sense an arc runs and whether a curve runs on from another one; and from the sketch as it was carried where a fixed point stays and what moved. Carrying alone does not keep the sides: every place is carried by its own Face, and on a wall that becomes much shorter the end it had comes to lie beyond a point that stood behind it.

**The origin is a place like every other**, carried by the same rule, and the flat is laid out from it again. It need not lie on a Face: a wall may become shorter than the height of the origin, or a hole be cut where it is. The Face it was on is laid out about it all the same, so the origin and all points stay where they were in space.

| The origin comes to lie | The flat |
|---|---|
| on a Face of its reference | is laid out from its place there |
| in a hole of its Face, or beyond its boundary, where the Surface goes on (a plane, a cylinder, a cone short of its apex, an extrusion) | is laid out from its place on the Surface: the development in closed form goes on there |
| beyond a Face whose development is computed, or which is strained | is laid out as if the map went on beyond the nearest place of the box of the Face by its derivatives there |
| on several pieces of a split Face | from the first piece that holds it, or else from the first whose Surface goes on to it |
| at the apex of a cone or beyond it | the origin is lost (`Lost` for its reference): the flat has no direction there |
| where the Surface has no data (beyond the rim of a round, the knots of a NURBS Surface) | the origin is lost likewise |

This carries the sketch when Faces change before it. A feature after the sketch (Split Line, Extrude) does not lay the sketch out again on the Faces as they are when it regenerates: it takes the images the sketch drew with its own flat (section 12, Faces changed since the sketch).

### 7. Turns in the sketch

The sketch gets R from its feature as data, just as it gets its frame.

- **A point lies on the turn it lies over.** Its coordinates say which turn that is, and its place keeps it (section 6). A point dragged across an end of the main turn moves onto the next turn, and its place on the Faces continues across it.
- **A relation may name a point or an entity on another turn**: its copy under R^k, with k fixed when the relation is made (from the turn the pointer ran to). The quantities of a copy are those of the point or entity moved by R^k. R is fixed during a solve, and its derivatives are those of a motion. So a line from p to the copy of p one turn on is a ring around a cylinder. A spline whose end coincides with the copy of its start, with the end tangent equal to the copy of the start tangent, closes smoothly around the part.
- **Two curves meet where their images meet**: in the flat, that is where one curve meets the other or one of the other's copies (R^k as far as their boxes reach). This also splits a curve where it meets its own copy.
- **An edit after which a curve lies over itself is refused** (`OverlapsItself`, naming it): on a cylinder a line along the circumference that is longer than the circumference, on a cone a circle about its tip. Such a curve bounds nothing, and with it the sketch has no regions and no feature on it regenerates, so the user is told at the edit, as for an edit that takes an entity to nothing ([sketch-solver.md](sketch-solver.md), rule 11), and the sketch stays as it was. Construction geometry bounds no region and may. What is no edit goes on, also as there: a drag, undo, a file that is opened, and Faces that become smaller than what is drawn around them; there the sketch feature fails with the same error until the curve is shorter, and an edit that finds the curve over itself already is not refused for it, nor for the pieces it cuts it into.
- **Errors.** A relation to another turn when the Faces no longer form a band (a Face of the ring was lost upstream) is a lost reference.

### 8. The images are exact wherever an exact Curve exists

**Rule: the image of an entity on a Face is the Curve on its Surface over Ψ_f ∘ c. That Curve is exact wherever Ψ_f carries the entity's curve to a kind of PCurve (Line2, Circle2, Ellipse2, Sinusoid2, Nurbs2), and it is the analytic Curve (a line, a circle, an ellipse) wherever it is one. A curve fitted within the accuracy of the kernel's fits (a Nurbs2 by `Surface::fit_pcurve`) is used only where no exact one exists.** Turning a Curve on a Surface into the analytic Curve it is happens in one place in `pm-geometry`. Nothing does that in general today; the intersections do it for their own cases, and they will use the same function.

**A fit starts from the spans of the entity without a piece within its accuracy.** The spans of an arc end at the quarters of its circle, and the ends of a piece lie anywhere beside them. When the sketch is regenerated its points are carried to their places on the Faces, which moves them within the accuracy of Ψ_f: a half circle then ends a little before or behind its second quarter (1.2e-10 rad behind it in a measured case, while the open sketch, with the points where the user put them, ends on it exactly). As a span of its own such a piece gave no regular spline, and the image could not be formed: the parameters on the patch come from Newton, which stops within a tenth of the accuracy of the fit, and over the piece they do not advance by more than they may miss. Every fit of a curve therefore leaves out a break that bounds a piece whose exact points at its end or its middle deviate from the one at its start by no more than the accuracy of the fit, measured as the fit measures its deviation (`fit_breaks` in `pm-geometry`): such a piece holds nothing the fit could tell apart from the span beside it. The rule lies in the fit itself, so it holds for every caller and does not depend on how the points are found, by Newton on the patch, by geodesics for a curve at a distance across a Surface, or on a blend, as long as they are accurate to a fraction of the accuracy of the fit. The fit of a Surface over a region cut elsewhere starts from its spans by the same rule, measured by chords across the region. The breaks a fit on an offset or a straight Surface adds at a kink of it (`Surface::breaks_at_kinks`) lie at a chord of twice the accuracy from the crossing on each side, measured by the speed on that side, so that the same rule keeps them.

A piece kept because it is a little longer than the accuracy has a limit of its own, stated with the fit (`Nurbs::fit`) and measured for the curves at a distance across a Surface in [offset-surface.md](offset-surface.md#open).

**An image is split at a pole it runs through.** A PCurve cannot pass a pole, because u jumps there. Each piece ends on the pole, with u there the limit along the piece, as the kernel's intersection curves through a pole do.

**The image of a closed curve is closed where its two ends are one point of the Face.** A circle, an ellipse or a closed spline runs on smoothly across its ends because it has a period. Where it lies on one Face as a whole and the two ends of its image are one point of the Surface, decided within the linear resolution as for every two points, its PCurve repeats with the period of the curve, also where it is fitted: moved by exactly the whole periods of the Surface that the curve winds around it by, and closed where it winds around none. So it becomes a ring Edge without a Vertex that has no seam. The whole periods are never the raw difference of the parameters at the ends, which agree only within the accuracy of Ψ_f. The two ends are always one point of the flat, but two points of the Face where they lie on two turns: a closed curve around the centre of turns about a point starts on the cut and ends on it one revolution on, on another turn. Its PCurve is open, as is that of a curve that starts on a pole, where u jumps. **A ring is only a curve whose Curve and PCurve repeat over its range** (`EdgeRef::repeats_over_range`): a ring Edge can be cut anywhere, which an open PCurve cannot. The one piece of a closed curve through a pole, which `pieces` starts and ends on the pole, therefore becomes an Edge from one Vertex at the pole around to it: its two ends are one group of points, and the Face inside it closes at the pole by its move along the pole line. Extrude refuses to raise that Face (`Thicken(SideFails)`): the Vertex marks a place of the Edge, so the side of the Edge would be closed at both ends by the one line between the images of the Vertex, a seam Thicken does not build.

| Face | Entity in the flat | Image |
|---|---|---|
| a plane | every entity | the same entity: a line, a circle or an arc, an ellipse, a spline (Φ is a motion) |
| a cylinder | a line along the axis (along y) | a line |
| a cylinder | a line across the axis (along x) | an arc of a circle, or the circle where it closes around |
| a cylinder | a line in any other direction | a helix: the Curve on the cylinder over a line in (u, v), exact |
| a cylinder | an arc, a circle, an ellipse | the Curve on the cylinder over an ellipse in (u, v), exact |
| a cylinder | a spline | the Curve on the cylinder over a spline in (u, v), exact: its control points mapped |
| a cone | a line through the image of the apex | a line (a generator) |
| a cone | an arc about the image of the apex | an arc of a circle (a parallel) |
| a cone | every other entity | the Curve on the cone over a fitted spline in (u, v) |
| every other Face | every entity | the Curve on its Surface over a fitted spline in (u, v) |
| a Face with a smooth pole | an entity through the image of the pole | split at the pole; each piece as above |
| any Face | a fixed curve converted from a Curve on the Faces (section 10) | that Curve itself |

On a cylinder, an ellipse in space (the section of the cylinder by an oblique plane) is a sinusoid in the flat, not a line. A sketch has no sinusoid entity, but such a Curve comes into the sketch by Convert from an Edge and keeps its exact image.

### 9. What lies beyond the Faces

In the flat, the Faces are the images of their Loops under Φ on every turn. **An entity lies on the Faces where it lies inside one of these images. Beyond them, and beyond the cut, half a revolution from the origin (section 4), it lies on nothing and has no image.** Lengths there are measured in the metric of the sketch, which fades into the flat's own (section 5).

The sketch holds the boundary of its Faces (their Edges that are not joins, holes included) as the fixed curves of an implicit derivation, made with the sketch and never removed, as a 3D sketch holds the planes of its frame. These curves are named after the Edges. Each is the image of its Edge on the turn on which the middle of the Edge lies (section 4); where it runs on beyond the cut, the part beyond is laid back by the turns that bring it within the reach. With them, the user sees where the Faces end and can put points on their Edges and Vertices, and the curves of the sketch are cut at the boundary. The derivation follows the Faces the sketch lies on, never those of a feature after it: an Edge made since the sketch is no curve of its boundary (section 12, Faces changed since the sketch).

| Entity | Image |
|---|---|
| inside the Faces, on any turn | the whole curve, as a chain across the Edges it crosses and the poles it runs through |
| crossing the boundary of the Faces or the cut | the pieces inside, split there |
| along the cut | the whole curve, on one of its sides (section 4) |
| outside the Faces, over a hole, between the two sides of a sharp Edge, or beyond the cut | none |

What takes an image as a whole (a path, a guide, Convert) refuses an entity that leaves the Faces, with `LeavesFaces` naming the entity. What takes pieces (the regions, Split Line, Extrude) takes the pieces inside.

### 10. Convert in a Surface Sketch

**A Surface Sketch converts what lies on its Faces: a Curve on one of their Surfaces is flattened through its PCurve**, by the same map that lays the boundary, on the turn on which its middle lies, or nearest to where the sketch has it (section 4). That covers an Edge inside the Faces, or a Curve of another Surface Sketch or of a Projected Curve on the same Faces. Its image is the source itself (section 8). A source that does not lie on the Faces is refused (`NotOnFaces`): putting it onto them is a projection, which is the Projected Curve (later). An Edge of the boundary is in the sketch already (section 9): a Convert of it takes that very curve with its Points instead of laying a second one on it, because a sketch takes every object once ([sketch-outside.md](sketch-outside.md), Linked to the model).

Offset works in the flat. On developable Faces it gives the offset along the Faces. On a strained chart the distance is the planar distance in that chart. Intersection and Silhouette require a plane (`PlanarOnly`).

The offset follows chains of lines, arcs and fixed Curves. A closed fixed Curve with no endpoints forms its own chain, and its offset closes as smoothly. So does a fixed Curve that ends at the Point it starts at, but with a corner at that Point, treated as in the table. The signed area integral over the actual Curves determines the outside of a closed chain, even when its endpoints alone enclose no area. An open chain follows its first piece. Reversing a piece for travel exchanges its endpoint assignments where its own parameter runs backwards.

| At a corner | Result |
|---|---|
| The displaced ends meet | Share one Point |
| The offsets diverge | Connect the ends with an arc about the corner |
| The offsets cut into each other | Trim at the nearest resolved crossing |
| A piece collapses, the offset loses regularity, or no unique crossing closes the corner | Refuse the offset and identify its source |

A moved fixed Curve retains its derivation key and gets its own fitted parallel where necessary. Its original Curve on the Faces belongs to the source alone. The new image comes from mapping the offset back through the chart. Area evaluation is linear in the number of pieces with quadrature where needed. Each general piece needs one offset fit, and each inside corner needs a Curve intersection.

### 11. The regions of a Surface Sketch are the pieces of its Faces

**The regions of a planar sketch are the bounded pieces into which its curves cut the plane. The regions of a Surface Sketch are the pieces into which the images of its curves cut its Faces.** They are found on the Faces, not in the flat. The images of the pieces of the curves (cut by sections 7 and 9, construction geometry left out) are imprinted into a copy of the Faces as one sheet, joined along their smooth Edges (`imprint_face`). Every connected piece of that sheet is a region, so a region can span several Faces. Only on the Faces does one rule cover holes, seams, rings and poles: a band between two rings around a cylinder is a region, whereas in the flat it is an endless strip.

As in the plane, a curve that bounds no region (an end inside the Faces, or a bridge) leaves no Edge: a new Edge with the same piece on both sides is not a boundary. The piece outside every closed curve is a region too, because the Faces are bounded.

A region is named as in the plane: `Region(sketch)`, by the entities that bound it and their sides. Where an Edge of the boundary bounds it, that Edge counts through the derivation of the boundary. The view of a region carries its triangles on the Faces and in the flat.

**Rule: a region is shown by the triangles of the laid Faces it lies on, whole where its boundary does not touch them and cut by the sides of its boundary that touch them where it does.** The laid Faces do not change while the sketch is open, so a region needs only its boundary: the lanes of its Faces of the imprint, sampled to the quality of the view and laid into the flat, with the region on the left of every side. A triangle of a laid Face that no side of that boundary touches lies wholly inside the region or wholly outside, and so do all the triangles that hang together with it without a touched one between them. A triangle the boundary touches is cut by those sides alone: its corners and the sides are triangulated, every triangle of that that overlaps it is clipped to it, and the side of the region a piece lies on is told by the sides of the boundary, from the exact orientation of the points given. A region therefore has one piece per laid triangle inside it and, in a triangle its boundary touches, a number bounded by the sides that touch that triangle; it lies on the laid triangles wherever the view shows them, and showing it costs nothing for the other Faces of the Body.

The name holds the bounds the region has on the sketch's own Faces. A feature after the sketch finds the region by that name and takes its pieces of the Faces as they are, which Edges made since the sketch may bound or cut without changing the name (section 12, Faces changed since the sketch).

### 12. What a Body takes from a Surface Sketch

| Use | Takes | Result |
|---|---|---|
| **Split Line** (new feature) | a Surface Sketch | its Faces in the Body as they are, split as the sketch's regions split them (section 11, and below); the new Edges are named after the entities they come from. Fails with `NothingSplit` if no curve splits a Face. The feature also splits a Face along a line of its Surface, without a sketch ([surface-features.md](surface-features.md#split-line-along-a-line-of-the-surface)). |
| **Extrude** | regions of a Surface Sketch, a depth d > 0, Reverse, the results of every extrude | The pieces of the Faces as they are under the regions (below), offset by d along the normals of the Faces (offset Surfaces of their Surfaces) and joined to the pieces by side faces along the normals: the solid Thicken builds from the pieces as a sheet, the same construction rather than a second one. Without Reverse it goes the way the Faces face, with Reverse into the material. The result is as for every extrude: Add raises the regions (emboss), Remove sinks them (deboss), and New body and Intersect are also offered. The options that need a plane (draft, a direction, ends at objects, the offset start) are not offered. Fails with the errors of Thicken (`Collapses` where d reaches a radius of curvature on the concave side) and of the Boolean. |
| Sheet Extrude | entities of one Surface Sketch | Whole images in contour order, extruded together along one direction. For a profile in no plane the default direction is the normal at the sketch origin. See [Surface features](surface-features.md). |
| sweep path, loft guide | entities | their images: chains of exact Curves where section 8 gives them; `LeavesFaces` |
| Convert into another sketch, Pierce | entities and points | their images, and S_f(Ψ_f(p)) for a point |
| Revolve, Planar Surface, Hole, every profile in a plane | – | refused as a reference of the wrong kind: a Surface Sketch has no plane |
| Transform Sketch ([sketch-copies.md](sketch-copies.md)) | the sketch | a copy or a linked copy, on its Faces, on others or laid flat into a plane; a move, and a motion of a copy on Faces, are refused with `SketchOnFaces`, naming the sketch |
| the copies of a mirror or a pattern of a feature that uses it | – | refused with `SketchOnFaces`, naming the sketch |

**Rule: whatever would move a Surface Sketch refuses it with `SketchOnFaces`.** A Surface Sketch lies on its Faces, and by the rule of [transform.md](transform.md) (section 7) what an object lies on does not move with it: a moved Surface Sketch would no longer lie on its Faces. A Surface Sketch is a sketch, so the error is not that of a reference of the wrong kind. The same holds for the copies that a mirror or a pattern makes of the features that use it, until mirror and pattern put the sketch on the images of its Faces (Later).

#### Faces changed since the sketch

**Rule (decided on 2026-12-19): the images stay those the sketch drew with its own flat, as long as a Face keeps its Surface. A feature after the sketch takes the pieces of the Faces as they are under its regions. An Edge made since the sketch bounds a piece, but it is no bound of the region's name, so the name stays valid.**

**Rule (decided on 2026-12-20): a region lies within the Faces of the sketch. The part of a Face as it is that lies beyond every Face of the sketch on its Surface lies under no region, as a Face new since the sketch does. So the boundary of the sketch's own Faces on that Surface bounds pieces there, like an Edge made since: it is imprinted where the Face extends beyond it.** A join between two Faces of the sketch has no image, since it bounds nothing in the sketch; where one of the two Faces is gone and the other has grown across the join (a round deleted and patched, a round end buried by a block flush with the planes), only the join separates the part beyond from the regions.

Between a Surface Sketch and a feature that uses it (Split Line, Extrude), other features may change its Faces: raise one of its regions, cut a hole, split a Face, trim a rim. Laying the sketch out again on the Faces as they are would not keep its images: the flat of least strain is defined over the Faces themselves (section 2), so a hole cut since changes it, the curves of the boundary no longer lie on their Edges, and the bounds that name a region (section 11) would change with every Edge made since. So the images are those of the sketch on its own Faces, and the feature finds where they lie on the Faces as they are:

1. **Images.** The pieces of the curves of the sketch on its own Faces, cut as for its regions (section 11), each the Curve on its Surface over its curve in the parameter plane (section 8), the boundary included; and the joins between two of its Faces on different Surfaces, on each side the Edge of the join over its own curve in the parameter plane of that Face, cut where the pieces of the curves on that Face end on the join, places one point within the linear resolution being one. The ends of pieces at one place on a side of a join are one point. The two sides of a join are cut each at its own places: the pieces on either side cross it at parameters of its Edge that agree only within the accuracy of their curves in the parameter planes, fitted where a Face is laid flat by a fit, and a side cut at the places of the other would keep a stretch shorter than the resolution between two places that are one point.
2. **Cut by the Faces as they are.** Each piece is cut by every Face as it is that lies on the same Surface: in space, where it crosses or runs along the boundary of the Face, as every curve is cut by a Face. A stretch inside the Face is a piece on it, ending on the Edges it crosses; a stretch along an Edge covers that Edge. On a Face unchanged since the sketch this gives the pieces the sketch cut, which stay as they are, and a join is an Edge of the Face. Of a join only the stretches inside a Face are kept: there the Face extends beyond it; along an Edge it is that Edge. Over a range where the Curve and its curve in the parameter plane repeat (a closed curve, from a node around to it, or the whole of it), the two ends of the range are one point, and a place on the boundary of a Face at one end is the place at the other. The start of a closed curve without nodes is moreover no place of it: where the curve lay whole on its Face and is cut now, the stretch after the last place where it meets the boundary runs on across the ends of its range to the first, so that it is cut only where it crosses and ends on the boundary at both ends; one that crosses no Edge and lies whole along an Edge (the Edge of the hole a region raised since left, or the rim of a dome) covers it as a whole and ends nowhere on it, as a closed curve that crosses no Edge has no Vertex. A stretch no longer than the linear resolution between a place on the boundary and the next place or an end of the curve is none: there the curve only passes the boundary.
3. **Pieces.** These pieces are imprinted into a copy of the Faces as they are, as the regions are into the sketch's own Faces (section 11). A new Edge along a join is named after the Edge of the join.
4. **Under which region.** Each piece of the Faces after the imprint lies under the region of the sketch whose Faces, on the same Surface, hold its points inside: each of its inner points that lies inside one of those Faces or outside all of them, not on one of their boundaries, decides, and so does one on the boundary between two Faces of one region (a join of two Faces of the sketch on one Surface, across which a Face has grown), which lies in that region; all decide alike, since the pieces of the curves and of the joins separate the regions from each other and from the part beyond; a piece whose points decide differently is a defect of the cut and fails as one. On a Face unchanged since the sketch the pieces are the sketch's own, each a Face of a region, and its first such point is enough. A piece that lies under none, beyond the sketch's Faces, belongs to no region.

**A Face whose Surface changed** since the sketch (rebuilt, replaced, moved) lies under no image: the images are Curves on the Surface the sketch drew them on, with their curves in its parameter plane, and they do not lie on another one. So no piece of it lies under a region, as no piece of a Face that is gone. A region all of whose pieces lay on such Faces has no piece on the Faces as they are. Whether a Face keeps its Surface is decided as for a curve converted from it (section 10): the same Surface, exactly; a feature that keeps a Face keeps its Surface, one that rebuilds or moves it makes another.

**What the feature makes of the pieces.** Extrude thickens the pieces under the regions it names; a region without a piece is lost to it (`Reference.Lost`). A side stands on an Edge of the pieces and is named after the entities lying on that Edge, as before; an Edge made since that no entity lies on (the window of a hole, a rim trimmed since) names its side after itself, as Thicken names a side after the Edge it stands on; so does a new Edge along a join, named after the Edge of the join. Split Line splits along the images that lie between pieces under two different regions, or under a region and under none: the bounds of the regions, the boundary of the sketch's Faces included where a Face extends beyond it, whose Faces are named after the Edge of the join. An Edge made since splits nothing, and neither does an image between two pieces under no region.

| Since the sketch | The Faces as they are | What the feature takes |
|---|---|---|
| nothing changed them | the sketch's own Faces | the regions themselves |
| a region raised or sunk | the Face holds a hole along the curve of the region | the other regions as before; the image of the curve lies on the Edge of the hole and covers it; the raised region has no piece left |
| a hole cut beside the regions, a rim trimmed | Faces with Edges made since | each region its pieces around them; the sides along the new Edges named after them |
| a Face split (Split Line, an imprint) | several Faces on the same Surface | the pieces on every one of them; a region across the split is one region |
| a region cut in two | two pieces under the region | both, as one region |
| a Face whose Surface changed | the Face on another Surface | no piece on it |
| a Face gone | – | no piece on it |
| a window closed since (the hole that cut it filled or patched) | the Face grown across the window | the image of the window's Edge bounds the part beyond, which lies under no region; Split Line splits along it |
| a Face gone whose neighbour grows across their join (a round deleted and patched, a round end buried by a block flush with its neighbours) | the neighbour beyond the sketch's Face on its Surface | the join bounds the part beyond, which lies under no region; Split Line splits along it, and a side on it is named after the Edge of the join |
| every piece of a region gone | – | Extrude: `Reference.Lost` for the region; Split Line: `NothingSplit` where nothing else splits |

### 13. What the user sees and does

The user draws on curved Faces as on a plane, and never has to guess where a curve lands or how far a length is true.

#### Opening and choosing the Faces

- **Opening.** The context menu of a Face that is not planar (`FaceMesh.planar` false) offers Surface Sketch. The tab Sketch offers the same command, which asks for a Face. The sketch opens on that Face, and the point under the pointer becomes the origin.
- **Choosing the Faces.** The page of the sketch has the field **Faces**. While the field is active, a click on a Face adds or removes it. A Face that is not joined to the set by a smooth Edge is refused, and the reason is shown at the Face. The button **Add Tangent Faces** adds every Face joined to the set by smooth Edges, as Select Tangent Chain does for Edges. While the field is active, the Faces that can be added are outlined.
- **Refusal.** A set of Faces that cannot be laid flat (`DevelopmentsDoNotFit`, `NoSmoothCover`, `FlatteningOverlaps`, `FlatteningFolds`, `NoFlattening`) is refused as a whole: the command does not create the sketch, and the field keeps the Faces it had before the click or Add Tangent Faces. The message, from the i18n, says why and what to do (section 2, section 4, Errors), and the Faces, paths or points the error names are outlined on the model. When the Faces of an existing sketch stop fitting after an upstream change, the sketch fails as a feature does, with the same message.
- **Display.** The Faces of the sketch are shown as they are; the rest of the model is faded.

#### Drawing on the Faces (wrapped)

- **The point under the pointer** is found on the mesh of the Faces. The kernel sends the flat coordinates of every point of the mesh on the main turn, and the UI interpolates within the triangle under the pointer.
- **The turn follows the way the pointer went.** The UI keeps track of the turn the pointer is on. At every move of the pointer, and at every move of the camera while a tool is active, it takes the new point on the turn nearest the previous point: of the candidates R^k(p), the one nearest the previous point in the flat. Between two events the pointer moves only a little on the Faces, so the nearest turn is the one it went on to. Running once around a cylinder (turning the view while the pointer stays on the Faces) puts the pointer one turn on, and running back takes it back. When the pointer leaves the Faces and returns elsewhere, it takes the nearest turn, the shorter way. A tool's next point and every snap use this point, so a line ends on the turn the pointer ran to.
- **Visible curves.** Curves are drawn where they are visible. What lies behind the Faces is not drawn, but in the display style Wireframe, which draws no Faces, everything is. The sketch asks the viewer for every point it draws whether Faces lie in front of it, at every frame and for the camera of that frame. No answer is kept from one frame to the next, so none can be out of date after the camera, the model, the section or the size of the view changed. The viewer answers with a ray through a tree of boxes over the triangles of each Face, which it builds when the first ray comes near the Face and keeps as long as the mesh of the Face: at most 28 bytes per triangle. Picking uses the same trees.
- **Snapping across turns.** Points and curves snap on every turn. After running once around, snapping onto the start of a line makes its end coincide with the copy of its start one turn on (section 7): a closed ring.

#### Unwrapped

- **The turns are shown.** The main turn is drawn as the Faces are, its ends dashed: straight lines or rays through the Faces half a turn on either side of the origin (section 4). The turns beside it are drawn as shadows (lighter, without shading, labelled +1, −1, … at their middle), as far as the sketch reaches and one more on each side. For turns about a point, the shadows reach the cut, half a revolution on either side of the origin, which is drawn as a line.
- **Every curve on every turn.** Every curve is drawn on every turn shown, all alike: the turns are the same Faces, so a curve lies on all of them. A line that runs from the main turn into the next one can be seen to come back into the main turn from its other side, where it lands on the Faces again. A curve on any turn is picked as its entity, and snapping to it on another turn relates to the copy (section 7).
- **Drawing.** Picking and drawing work on every turn.

#### Unwrap and Wrap

- **The button** stands in the corner of the 3D view, below the buttons that exit and discard the sketch. It reads **Unwrap** while the sketch is shown on its Faces and **Wrap** from then on until it is shown on them again, disabled while a movement runs.
- **Unwrap:** the Faces, and with them the entities and the regions, move from their places on the Faces to their places in the flat, laid into the tangent plane at the origin (the frame of the sketch), over about half a second. The camera turns to look at the flat from the front, and the rest of the model is hidden. Then the shadow turns, and the curves on them, fade in. A curve on another turn moves from its place on the Faces to its place on that turn, so the user sees it unroll off the Faces beside the main turn.
- **Wrap:** the shadow turns fade out, then the same movement runs in reverse.
- **The movement is computed by the kernel, stage by stage.** At a stage s from 0 (on the Faces) to 1 (in the flat), the kernel gives every corner of the laid meshes its point and normal, on the main turn and on every turn shown. **Where every Face is developable with its development in closed form, the Faces bend through shapes that keep their lengths:** a plane moves rigidly, a cylinder of radius r through cylinders of radius r / (1 − s) over the angle (1 − s) · Δu, a cone through cones about the same apex with cot α_s = (1 − s) · cot α. Each Face is pinned at a ruling: the Face of the origin at the origin, every other at the middle of the Edge that joins it to the Faces laid before it, so the Faces stay joined at every stage. The turns beside the main one follow by the motion R_s that carries the main turn onto the next at that stage, from the identity at s = 0 to R at s = 1. **Where a development is computed, and where a Face cannot be unrolled, no such bending is known**, and every corner moves straight from its point on the Faces to its point in the flat; both ends are exact. The UI asks for one stage at a time and shows the stage answered last, so a slow kernel shows fewer stages, never old ones.

#### Knowing what the flat does

- **Status line.** The status line of the open sketch says what the flat is, e.g. "3 Faces · lengths true", or "3 Faces · lengths change by up to 2.4 %, angles by up to 1.3° in the flat", followed by "· goes around" where there is a band. The change of angles is the largest of section 5.
- **Strain tint.** Unwrapped, a button tints the Faces by the strain of the flattening, from none to the largest, so that the user sees where the flat is not true: by the change of lengths, or, with a second button, by the change of angles.
- **Dimensions.** A dimension shows the length on the Faces, which is the length it holds (section 5).

#### What the UI computes

For every point, the kernel sends its place on the Faces and its place in the flat on the main turn, together with R, and for the animation every stage it shows. The UI only does four things: it interpolates within a triangle (the pointer and the curves drawn on the Faces), moves curves by R^k (to draw them on every turn), chooses the turn of the pointer, and chooses when to ask for the next stage of the animation. None of this decides anything about the model: R, every place and every stage come from the kernel, and the turn of the pointer is the user's input, as the pixel position of the pointer is.

### 14. Where it lives

- **pm-numerics:** the rigid motion of the plane (`Motion2`), of which R and the layout of the Faces are made.
- **pm-geometry:**
  - The development of one Surface (`Development`): the closed forms and the computed development, with the rule of section 2 that decides whether a Surface is developable.
  - The analytic Curve of a PCurve on a Surface, in one place (section 8).
  - The length of a segment or a curve in a metric of the plane, with its derivatives (section 5).
  - The parameters a place is carried by (section 6).
- **pm-geometric-algorithms:** `Flattening` of a set of patches (a Surface over the region of a Face), with joins (a pair of PCurves of one Edge on two patches) and the origin, all given as data. It provides Φ_f, Ψ_f, R, the turns and the reach, the largest change of lengths and angles, together with the developments laid out and their fit, the least strain over the poles, the proof that the flat is one-to-one, the images of curves cut into their pieces, the boundary curves, the laid meshes and the stages of the animation, and the metric of the sketch over the Faces. It reports the joins that do not fit, the ways that go around and the patches that overlap; it knows no Faces. It lives here rather than in pm-geometry because the proof needs the planar curve intersection of this crate.
- **pm-sketch:**
  - R as data, and references to a point or an entity on another turn.
  - The intersections of curves with their copies.
  - Length relations measured through a metric that the feature hands over (the flat's own on developable Faces and beyond the Faces).
  - The places of the points.
  - The implicit derivation of the boundary (built on `FixedCurveEntity`, which exists).
- **pm-features:**
  - The placement `SketchPlacement::Faces { faces, origin }`.
  - The checks of the set of Faces (`NotTangent`), the holes and bands and the Faces without two sides (`NoFlattening`), and the points without a smooth cover (`NoSmoothCover`), decided from the topology and the Surfaces of the Faces and passed to the flattening as data; the errors of the flattening (`DevelopmentsDoNotFit`, `FlatteningOverlaps`, `FlatteningFolds`) named by the Faces of the patches and joins it reports.
  - The flattening, kept in the cache per set of Faces and Surfaces.
  - The carrying of the places.
  - The image of an entity, of a point and of a region, computed **in one place**: the placement of the sketch. Today about 20 files ask the frame of a sketch themselves; they will ask the placement instead.
  - The regions by imprint, Split Line, and the Extrude of a Surface Sketch.
- **Protocol and file:**
  - The placement `faces`, and the places of the points (in the file, so that a reopened sketch follows its Faces as before; also those of the points a derivation yields, which files from before lack and an older kernel refuses).
  - In the file, how the flat goes around: `turns`, a translation `beside` or a rotation `about` with its angle unrolled, which may be more than half a revolution. Files from before have `turnMotion` in its place, the motion alone with the angle of the shorter way round. They counted the turns of a wide cone the other way, so where a turn is wider than half a revolution their turns change their sign when the sketch is laid on its Faces.
  - The view of a Surface Sketch adds the flat coordinates of the Faces' mesh on the main turn, R, the images with both places of every point, and the largest strain.
  - The errors that refuse a set of Faces, with the Faces, paths and points they name.
  - The protocol gets a new version.
- **UI:** the command and the field Faces with its refusals; the wrapped and unwrapped views with their turns; the animation; the status line and the strain tint.

### Errors

| Error | When | The message says |
|---|---|---|
| `FeatureError::Reference` | a Face is lost | as for every lost reference |
| `NotTangent` | a Face is not joined to the others by a smooth Edge; names the Face | the Face is not joined to the others tangentially; choose Faces that are |
| `NoFlattening` | two independent ways go around the Faces, they close over a handle or without a boundary, or they have no two sides (section 4) | these Faces close on themselves and cannot be laid out in a plane; leave out Faces so that they open |
| `DevelopmentsDoNotFit` | the two developments of an Edge that joins developable Faces do not meet, or a Face of double curvature is joined to a developable one (section 2); names the Faces of every such Edge | these Faces cannot be laid flat together with their true lengths (for example cylinders of different diameter around one band, the Faces around a rounded corner, or a round of double curvature beside a Face that unrolls); remove one Face of each outlined path |
| `NoSmoothCover` | a Face reaches a point where its Surface is not smooth (section 2); names the Face and the point | the Surface has a tip there; sketch on Faces that stay clear of it |
| `FlatteningOverlaps` | the flat lies over itself (section 4); names the Faces that come to lie over each other | the Faces wind over themselves when laid flat; fewer Faces, winding less than once, can be laid flat |
| `FlatteningFolds` | the least strain folds the Faces | the Faces are curved too strongly to be laid flat together; fewer Faces can be |
| `FlatteningFails` | the flattening does not converge | a failure of the kernel |
| `OverlapsItself` | a curve that bounds a region lies over itself on the Faces, going around them more than once (section 7); names it; an edit that would make it so is refused | it runs around the Faces and on along its own start; make it shorter than once around |
| `LeavesFaces` | per entity, naming it | as for errors of entities |
| `NotOnFaces` | Convert of a source that does not lie on the Faces | the source does not lie on the Faces |
| `NothingSplit` | Split Line: no curve splits a Face, or no Face lies in the plane of the sketch | no curve of the sketch splits a Face |
| `SketchOnFaces` | a Transform Sketch, a mirror or a pattern would move the sketch off its Faces (section 12); names the sketch | the sketch lies on its Faces and does not move with a copy |
| the errors of Thicken and of the Boolean | Extrude of a Surface Sketch | theirs |

## Cost

- **Flattening:** closed forms O(1) per point; a torus once the integrals along the meridian over its Faces and the fit of two numbers. The computed development and the least strain are computed once per set of Faces and Surfaces and kept in the cache. The least strain costs per grid the quadrature, the proof against folds, and per step of Gauss–Newton and per growth of the damping one Cholesky decomposition of its normal equations within their envelope, about two rows of control points wide; the decomposition sums the entries of four rows by four columns side by side, each in its own order, so that the factor is that of a sum one term after the other in every bit. Measured on the whole side of a lofted belly with the openings of a spout and a tail (six grids up to 79 × 75 control points, 11 853 unknowns): 0.84 s in the release build on 16 threads and 3.2 s in the browser, whose kernel computes on one thread; of that 0.7 s are the meshes of the flat for the display.
- **Fit of the developments:** one comparison of two motions per join that closes a path; O(number of joins).
- **One-to-one:** once per flattening, the crossings of the boundary curves of the main turn and of its copies within the reach in the plane, and one winding number per piece of the plane they bound.
- **Images:** exact ones O(1); fitted ones one `Surface::fit_pcurve` of Ψ_f ∘ c per entity and Face, one more per pole the entity runs through.
- **Lengths on the Faces:** free on developable Faces (the planar equations). Elsewhere, per length relation and Gauss–Newton step, a quadrature along the segment or the curve with the first and second derivatives of S and Ψ (16 to 32 points), split where it crosses the boundary of the Faces.
- **Places:** about 32 bytes per point (the Face, two parameters, the turn); carrying them costs one evaluation per point per change of the Faces, and the comparison with two copies.
- **Turns in the sketch:** one more kind of reference in `quantity.rs` (a quantity moved by a fixed motion). The intersections test each pair of curves against the copies their boxes reach.
- **Regions:** one imprint into a copy of the Faces per regeneration of the sketch. To show them, per Face of a region its boundary alone, sampled with the boundaries of the other Faces of the regions, and per laid triangle its boundary touches a triangulation of its corners and the k sides that touch it, O(k log k), and the clip of the O(k) triangles of that which overlap it; the regions of a laid Face share the search tree over its triangles, and no other Face of the Body costs anything. Unwrapped, the sketch fills each region at every frame as one path of its triangles, in time linear in their number: the fill closes every triangle, which closing each one explicitly would make grow with the square of the triangles of the region.
- **A feature after the sketch:** the pieces of the sketch again; the Faces changed since the sketch, from the difference of the two Worlds; per piece on a Face changed since, its crossings with each Face as it is on its Surface (a piece on a Face unchanged since stays as the sketch cut it, which is what the crossings would give), and so per side of a join on such a Face between its places; one imprint into a copy of those Faces; per piece of the Faces after the imprint, a classification of its inner points against the Faces of the regions on its Surface.
- **Dragging:** after every solve, the images of the moved entities as polylines (Ψ per point): closed form on developable Faces with a closed form, Newton otherwise.
- **Code:** the consumers of the sketch's frame (about 20 files) move to the placement.

## Order of the work

Steps 2 to 7 depend only on what the flattening provides, not on how it is computed. They are built first on developable Faces, whose flattening is exact and mostly in closed form, so that every result can be checked against the closed forms. The least strain comes last. Each step also solves the possible problems that [surface-sketch-possible-problems.md](surface-sketch-possible-problems.md) assigns to it, and writes their rules into this document before their code.

1. `Flattening` in pm-geometry for developable Faces: the closed forms and the computed developments, the rigid layout across joins and its fit (`DevelopmentsDoNotFit`), holes and bands, R, and the proof that the flat is one-to-one (`FlatteningOverlaps`). Also the analytic Curve of a PCurve on a Surface.
2. The Surface Sketch in the kernel: the placement with its Faces and origin; the checks of the set; R; places and their carrying; lengths in the metric of the sketch (the general integral, tested against the planar equations on developable Faces); references to another turn and the cuts with copies; the derivation of the boundary; the exact images as chains across Edges; the errors; protocol and file. Until step 8, a set with a Face that cannot be unrolled is refused with an error of its own (`NotDevelopable`), which step 8 removes.
3. The UI, unwrapped: the command and the field Faces with its refusals; the main turn and the shadow turns with every curve on them; the status line.
4. The UI, wrapped: the pointer on the mesh with its turn kept by continuity, and snapping across turns; the animation.
5. Paths and guides, and Convert and Pierce of the images.
6. The regions by imprint, and Split Line.
7. The Extrude of a Surface Sketch.
8. The least strain for Faces of double curvature: the smooth cover with its charts at the poles (`NoSmoothCover`), the least strain, the proof against folds (`FlatteningFolds`), the images through a pole, and the strain tint.

## Implementation ideas

These are not part of the sign-off. They are what is to be tried first, and decided while the code is written.

- **The fit of the developments:** lay out the developable Faces along a spanning tree of their joins. Every join outside the tree closes a path; compare the two placements of its Edge with the linear resolution over the size of the flat. Within: the path comes back. Otherwise, a path once around the band gives R (all such paths must give the same), and any other path is `DevelopmentsDoNotFit`.
- **The least strain:** a bicubic B-spline map per Face of double curvature over its box, with only the basis functions whose support meets the Face as unknowns. A developable Face is never joined to a Face of double curvature (section 2), so the least strain has only Faces of double curvature; the code keeps rigid pieces with three unknowns (their motion) for a later decision. The residuals are the entries of the strain in an orthonormal frame of the tangent plane: with g = L Lᵀ (the Cholesky factor of the first fundamental form), S = (L⁻¹ JᵀJ L⁻ᵀ − I) / 2, and the residuals √w · (S₁₁, √2 · S₁₂, S₂₂) at the Gauss points of each span that lie in the Face (the kernel's quadrature over trimmed Faces), w the weight times the element of area, together with the joins and R at the Gauss points of the shared Edges. They are quadratic in the control points, so they and their derivatives are exact, and the sum of their squares is E. Principal strains, the eigenvalues of S, would not be. The energy is the plain tr(ε²), without a barrier against folds: on the reported fills and on patches of spheres nothing came near a fold, and folds are proven absent per span by the Bernstein coefficients of det J.
- **Charts at a smooth pole:** the Surface as a graph over its tangent plane at the pole; Φ there a B-spline over that chart, joined C1 to the map over (u, v) as along a join.
- **Solving it:** Newton's method with damping on the normal equations, which are banded within a Face and coupled along the joins, decomposed within their envelope.
- **What holds the flat in the plane:** E does not change when the whole flat moves, so the solve holds one control point and one coordinate of a second one, across the direction between them. The first is the one the Face holds best, nearest to the middle of what it holds; the second has the longest lever about it. With a short lever a turn of the whole flat costs next to nothing, and the damping, which charges every control point that moves, lets it through only little by little: the solve takes step after step that turn the flat and do not change its shape.
- **When a solve ends:** a grid is solved to a tenth of the accuracy of the map, so that what changes from one grid to the next is the grid and not what the solve left. A short step alone does not show that the least is near, since the damping shortens it too. After each step the gradient is taken once more through the same decomposition (a chord step, about a fifth of the cost of a step):

| After the step | The solve |
|---|---|
| the chord step is within a tenth of the accuracy and at most half as long as the step, the damping is at most the one a solve starts with, no joins act | ends: the steps that would follow add up to less than the last one |
| the same, but joins act between two pieces | goes on: under the stiff joins the least lies along a narrow curved valley, where steps are short far from it |
| a step or chord step moves the map by less than a tenth of the linear resolution | ends in every case |
| anything else | goes on, from the chord step where that lowers E and no joins act |

- **Start values:** on each Face, the map that keeps lengths along the parameter lines through a point, laid out from the Face of the origin. The solve takes it as the bicubic spline through its points, with a pole one point. Integration retains every Surface span. The initial spline retains both ends of each axis and takes interior lines in order when both the gap from the previous retained line and the gap to the far end allow the mandatory first halving. The stopping width is the larger of 1/1024 of the axis extent and four parameter resolutions at the largest absolute parameter. A final halving therefore leaves at least two resolutions between knots. A periodic cubic needs at least four surviving spans. A grid that cannot support this refinement gives `NotComputed`. Further coarsening leaves out every other line of a direction only while the spline without them still is the start on the Face: while the strain between the two maps at the middles of the cells of the start on the Face, the difference of their derivatives in an orthonormal frame of the tangent plane, stays within a hundredth. Beyond the Face the Surface does not shape the flat (section 2), so it does not hold the grid fine either. So the first grid is as coarse as the start allows (the solve finds the least on few unknowns first, and takes more steps the more it starts with), and never so coarse that it cuts short the turn of a start that curls, as that of the flight of a screw does. Whether Gauss–Newton reaches a sector from there on a band of double curvature is to be measured.
- **The quadrature at the boundary:** the spans the boundary passes through are halved down to a lattice of parts a 128th of the patch wide, one lattice at every grid; each part counts the piece of the patch in it with its area at its centroid, an error of the second order in its width, about 6·10⁻⁵, well within the accuracy.
- **Refinement and folds:** a span is halved where the map changes between two refinements by more than the accuracy. Per span, det J_f is a polynomial of degree 5 in u and in v, and its Bernstein coefficients prove it positive. A span that reaches beyond the Face is halved until its pieces outside the Face drop out or the proof holds. The map of every grid is proven so before it is refined, and the first that folds ends the solve with `FlatteningFolds`: where turning over strains a Face less than lying flat, the least strain has a crease, which no grid resolves, so the refinement would never end.
- **Overlaps:** the boundary curves of the main turn in the flat (the fixed curves of section 9) and their copies, intersected with the kernel's planar curve intersection; the winding number at one point of each piece of the plane they bound.
- **The developments of an extrusion and of a developable NURBS Surface:** along their rulings, or as the least strain with its minimum 0.
- **Ψ:** by Newton, starting from the closed form or from a grid of the map.
- **Images through a pole:** split as the intersection curves through a pole are. Whether `Surface::fit_pcurve` fits a piece that ends on a pole as it is, or needs that end held, is to be measured; it refuses a curve that runs through one.

## Open points

- **Check of the differential geometry** by mathematicians: the strain energy and its invariance (section 2), the fit of the developments and its relation to the curvature enclosed (section 2), the smooth cover at poles (section 2), the proof that the flat is one-to-one (section 4), and the metric of the sketch (section 5).
- **Possible problems** found after the sign-off: [surface-sketch-possible-problems.md](surface-sketch-possible-problems.md). The maintainer solves them during development, in the steps named there.

Mirror and pattern are later (below).

## Later

- **Mirror and pattern** (undecided, 2026-12-04): a feature regenerated in a mirror image or at an instance of a pattern puts its Surface Sketch on the images of its Faces ([pattern.md](pattern.md), section 17). The user's direction so far: a pattern probably along the u and v directions, a mirror probably about x, y and z. Still to be checked: whether the rule of section 2 (the sketch looks from the side the Faces face) already gives the mirrored flat.
- **Keys for the turn:** a key while drawing that moves the pointer one turn on or back, in addition to running around.
- **Projected Curve:** a planar sketch projected along its normal onto Faces, as a feature of its own. It is also how a source that does not lie on the Faces gets into a Surface Sketch. Specified and built in [project-curve.md](project-curve.md).
- **Ends of the Extrude of a Surface Sketch** other than a depth (up to a Face, up to an offset of a Body).

## History

- 2026-12-03, first proposal: one Face; the domain of the integral was open; sketches over several Faces were left for later.
- 2026-12-03, the user's first review:
  - Sketches over several Faces joined tangentially are integral to the feature.
  - On a periodic Surface, the way the pointer runs around should decide in 3D how often a line goes around, and in 2D the user should see copies of the Faces, the main one drawn differently from the others.
  - Revised: several Faces, turns, and the UI of both views.
- 2026-12-04, the user's second review:
  - In 2D the curves on other turns are not faint.
  - A dimension shows the length on the Faces.
  - Curves are exact wherever possible: lines and circles on cylinders, the original entity on planes, splines only where nothing exact exists.
  - The method of the flattening is an implementation idea, not the plan.
  - The solve should follow the Faces when they change (e.g. a diameter), by their (u, v) rather than by turns alone.
  - An Extrude of a Surface Sketch uses offset Surfaces, connected properly.
  - No counter of turns at the pointer, and no curves drawn where the Faces hide them.
  - Holes and bands are told apart: a hole was cut out of a Surface, a band is a hole by itself.
  - Open points: the accuracy as proposed; the start values and the solver to be decided while coding; the origin to be proposed (now a place, section 6); changed images inherent; Convert of sources off the Faces unclear (now refused, the Projected Curve does it); keys for the turn later; the Projected Curve another feature.
  - Revised: sections 2, 4 to 8, 10, 12 and 13; Wrap became the Extrude of a Surface Sketch; developable Faces are always unrolled exactly.
- 2026-12-04: signed off by the user. Afterwards, mirror and pattern moved from the open points to later, with the user's direction so far.
- 2026-12-04, review after the sign-off, and the user's decisions:
  - The rigid developable Faces need not fit together: two of them around one band can give different motions R (a stepped shaft, a boss on a plate, a cone and a cylinder), and a ring of them around a corner of double curvature does not close. The user's decision: such Faces are not unrolled; the sketch is not created, with a message that says why and what to do (`DevelopmentsDoNotFit`). Where a ring fixes R as the identity, the flat is one piece.
  - A positive determinant proves no fold, but not that the flat is one-to-one: a screw flight over two turns, a band whose copies reach into each other, the two sides of a sharp Edge. The user's decision: disallowed, with a descriptive message (`FlatteningOverlaps`); the proof by the winding number of the boundary.
  - At a pole the map in (u, v) is not one-to-one, and a curve through the pole cannot be fitted as one PCurve. The user's decision: a smooth cover; where there is none, an error (`NoSmoothCover`). A cone up to its apex is therefore refused; a frustum is not. Images are cut at a pole.
  - As proposed by the review: the strain energy with the invariant norm, over the Faces themselves rather than their parameter boxes; lengths beyond the Faces measured in the flat; the turn of a place kept across a moved cut by the nearest copy on the main turn; Faces without two sides refused; developable Faces first in the order of the work.
  - The differential geometry is to be checked by mathematicians.
- 2026-12-04, second review after the sign-off: twelve possible problems, recorded in [surface-sketch-possible-problems.md](surface-sketch-possible-problems.md): where an image crosses an Edge, the cut of turns about a point, which Faces are developable, the stability of the parameterizations that places are carried by, the Transform of a Surface Sketch, the test of holes and bands, the animation, the strain of a band of a sphere, the metric at the boundary of strained Faces, the origin at a pole, the residuals and the energy of the least strain, and angles on strained Faces. The user's decision: the maintainer solves them during development. Both documents signed off by the user.
- 2026-12-05, during step 8: the rules of section 2 do not hold together where a Face of double curvature is joined to a developable one: a rigid developable Face, the flat C1 across the join, and the least strain refined to the linear resolution leave E without a least (the refinement only halved the change per step on a plate with the round of its rim). Offered: C0 only at such joins, the developable Face strained as well, or a bending term in E. The user's decision: such joins stay refused, by an explicit rule (`DevelopmentsDoNotFit` naming each join, section 2), and the code for rigid pieces in the least strain stays for a later decision. The table of fits follows the rule.
- 2026-12-05, after an audit of the plan against the code: the cut of turns about a point (P2). The reach was centred on the middle of the main turn, which was cut at the seam of a Face or where a ring of Faces met itself, so a seam or a join moved upstream moved the cut and changed which pieces of an entity have an image; and "turn" and "cut" had several meanings. The user's decision: centre on the origin, for rings of Faces too. The main turn is the flat of every Face once within half a turn of the origin by the turn coordinate (section 4), its ends straight lines or rays through the Faces; the reach half a revolution on either side of the origin. A turn is a copy of the Faces, a revolution 2π; the cut is the ray beyond the reach, the main turn has ends, a curve is split.
- 2026-12-05, after an audit of the plan against the code: two bands were not refused as section 4 said (a T of tubes ended as `DevelopmentsDoNotFit`, a torus with a hole passed every check), and sections 2 and 4 disagreed on a T of cylinders. Offered: the genus alone with the T left to the fit; refusal by the motions; or the exact rule that tells two independent ways that go around from one way whose developments disagree. The user's decision: the exact rule (section 4, at most one way around goes around): a handle refused by the topology, two independent ways that go around refused with `NoFlattening`. With developable Faces joined only to each other, the developments of one way agree, so the fit of section 2 keeps only Edges that do not meet.
- 2026-12-05, the possible problems of [surface-sketch-possible-problems.md](surface-sketch-possible-problems.md) solved during development; their rules are written into the sections, as the user decided after the audit:
  - P1, where an image crosses an Edge (sections 1 and 2): decided once, on the Edge, so the pieces meet there whatever the mismatch of the maps in the flat.
  - P2, the cut of turns about a point (section 4, above).
  - P3, which Faces are developable (section 2): one rule for every Surface, the agreement of the development along two paths within the linear resolution. Rejected: a list of developable kinds (offset, straight, blend and sweep Surfaces can all be developable), and the Gaussian curvature at samples, which has no length and so no derived tolerance.
  - P4, carrying places (section 6): the rule stays; its contract is stated at the Surfaces of the extrusion and at the carried parameters. No change needed the fallback of choosing among candidates by their position in space.
  - P5, the Transform of a Surface Sketch (section 12, [transform.md](transform.md) section 7): one error of its own, `SketchOnFaces`, for whatever would move the sketch off its Faces. Rejected: `WrongKind`, since a Surface Sketch is a sketch. The Transform moves bodies only today; when it moves sketches it refuses a Surface Sketch with this error.
  - P6 and P8, holes and bands (section 4): decided by R. Measured on spheres, the annulus of the old rule of holes strains a band about the equator by 18 % against 1 % with R from the least strain, and does not converge on wider bands or domes with a vent; so R comes from the least strain, and only a cap closed by a smooth pole comes back by a whole turn. The topological test of holes is gone.
  - P7, Unwrap and Wrap (section 13): the kernel computes every stage; Faces with a development in closed form bend with their lengths kept, the others move straight. Rejected: an interpolation in the UI, which would be geometry in the UI, and a morph through which a whole cylinder passes through itself.
  - P9, the metric beyond strained Faces (section 5): the metric of the Face the flat places a point on, continued beyond it and faded into the flat's own. Rejected: a partition of unity over all Faces, which cannot keep the Faces' own metric exactly on them where the bands of two Faces meet at a shared corner.
  - P10, the origin at a pole (section 2): x is the limit of S_u along the u of the origin.
  - P11, the residuals and the energy (Implementation ideas): the entries of the strain in an orthonormal frame; no barrier, as nothing came near a fold.
  - P12, angles on strained Faces (sections 5 and 13): angles stay conditions in the flat, and the status line and the strain tint show how much the flat changes them. Rejected: measuring an angle on the Faces where two curves meet, which needs the place of the meeting in the solver and still leaves directions at different places without meaning.
- 2026-12-05, the flight of a screw over 1.8 revolutions and more ended as `FlatteningFails` instead of `FlatteningOverlaps` (section 4). The least strain started from the points of its start at the Greville abscissae of a grid coarsened to at most 8 cells per direction, whatever the start did between its lines. A flat that curls by θ per span then starts with (4 + 2 cos θ) / 6 of its radius: at the 5 spans left to 1.8 revolutions, each more than 150°, about a third, a compression at which the energy is no longer convex, and the solve ran out of its steps. The rule now (Implementation ideas, start values): the first spline passes through the points of the start, and a line of the start is left out only while the spline without it still is the start within a hundredth of strain. Measured: flights over 1.5, 1.8, 3 and 6 revolutions are refused with `FlatteningOverlaps` (0.4 s to 3 s), one over 0.9 revolutions lies flat with 0.3 % of strain; the tests of the flattening and of the Surface Sketch that both states have take 22.6 s instead of 22.0 s together (side by side, the best of three runs each).
  - Rejected: a limit on the angle a span of the start turns by, which would be a second rule beside the accuracy of the spline and says nothing across a strip.
  - Rejected: the derivatives of the start as the ends of the spline. On a Surface of double curvature they do not belong to its points (the start keeps lengths along its lines, its points do not between them), and the spline swung at its ends by as much as it was to hold. It takes the points alone, without a knot at its second and second to last line.
  - Rejected: the comparison at the nodes of the start, where the two splines agree best and where a pole has no frame; it is made at the middles of the cells.
  - Known cost: beside a pole whose line the start spreads by a share of its first cell there, the first grid keeps the lines of the start across the pole, since the two splines smooth that spread differently (a NURBS dome with 34 cells toward its pole keeps them instead of 5, and takes 0.1 s to 0.2 s more, half of the difference above).
  - Found on the way, not solved: a band of a sphere in two halves needs 50 of the 60 steps a solve may take on its first grid of 8 by 8 cells per half, and more than 60 from one of 16 by 8, where it fails (since 2026-12-22 a solve may take 200, below). Traced, not yet understood: the steps come in rounds of about five. A large step at a small damping leads to a state where H is not positive; the damping grows by 4 per failed decomposition, six times and more, to a thousand times what it was; the step at that damping is tiny; and the damping then falls by 10 per step until the next large one. Each round lowers E by a few hundredths of what is left. The band in one piece, whose turn is exact in R, takes 6 steps. It is the next thing to look at in the solve: which term makes H indefinite after a large step (the strain of the narrow band bent in its plane, or the ties across the joins, which are not linear in the angle of R), and how the damping should come back from it.
- 2026-12-05, Faces curved so strongly that the least strain folds them ended as `FlatteningFails` instead of `FlatteningFolds` (section 4), after a long time: a cap of a sphere down to 126°, 137° and 160° from its pole after 16 s, 20 s and 100 s. Folds were looked for only once the refinement had come to rest, and it does not where the least strain folds: toward its rim such a cap is strained less turned over than stretched, the least strain has a crease there, and every finer grid follows the crease further, until the limit of the control points. The map of every grid is now proven against folds before it is refined (Implementation ideas, refinement and folds). Measured: those caps are refused with `FlatteningFolds` after 0.1 s; a cap down to 115° lies flat, strained by 56 %; in the 187 tests of the flattening and of the Surface Sketch no map of any of their 177 grids folds, so nothing that lay flat is refused. The proofs on the grids before the last add 1.9 % to the time of their solves (0.26 s of 13.7 s).
  - The risk taken: a map that folds on a coarse grid and would not on a finer one is refused. None was found; it would be a Face at the edge of folding, strained by more than half.
- 2026-12-05, the reports on speed. A face of a torus (R = 65.2, r = 34.1) failed with `FlatteningFails` after 61 s: the refinement asked the map to change by less than the linear resolution anywhere, which the first grid of 8 by 8 cells missed by 0.17 mm on a flat of 280 mm and no grid within the limits reached, the quadrature at the boundary changing with the finest grids. The strain was within 0.02 % of its final value on the first grid. Offered: a relative accuracy, the display accuracy of 0.01 mm, or the linear resolution as before. The user's decision: a torus is exact and can be laid flat in closed form, and keeping the linear resolution is no choice. Measured on the face of the report: with the meridians kept and the one radius of least strain, E is 1955 and the largest change of lengths 48 %, against 1052 and 45 % of the solved least strain; with the parallels kept and the middle meridian (equal area) 9296 and 93 %; the tangent cylinder of the outer equator 12772 and 125 %. Signed off: the closed form of the meridians for a torus and a sphere (rather than the fixed x = R u, y = r v, which stretches a fillet or a ring more and has no meaning on a sphere), and for every other strained Face an accuracy of a thousandth of the size of the flat (rather than 0.01 mm, with which strongly curved Faces stay around 0.2 s or more).
- 2026-12-05, found while building it: the closed form for a sphere depended on the sphere's axis, a hidden part of its parameterization (the tests that lay one cap on two spheres with their poles in different places disagreed). The user's decision: spheres stay solved (rather than a closed form by their own axis, instant but stretching a rotated or blended sphere more than necessary).
- 2026-12-05, the speed of the solved least strain, measured on the nearly flat NURBS fill of the drawing report: its first grid had 43 by 79 control points because the coarsening compared the splines also beyond the Face, where the fill is only extrapolated; compared on the Face, it has 8 by 8. The quadrature at the boundary followed it down to a 1024th of the patch, 47,000 points per grid; down to a 128th it takes a tenth of them. With the accuracy of a thousandth, the next grid moves that flat by 4e-4 mm against the allowed 0.057 mm.
- 2026-12-19, decided: Faces changed since the sketch (section 12). A feature after the sketch laid it out again on the Faces as they were in its input; on a Face of double curvature a region raised changed the flat, and every Edge made since bounded a region without an entity lying on it, so the feature failed (`FlatteningFails`). Now the images stay those of the sketch's own flat, and a feature takes the pieces of the Faces as they are under its regions.
- 2026-12-20, decided: a region lies within the Faces of the sketch (section 12). A Face whose neighbour on another Surface was gone since the sketch, grown across their join, held points beyond every Face of the sketch on its Surface that nothing separated from the regions, since a join has no image: a feature after the sketch failed with `Internal.Inconsistent`. Now the joins bound pieces there, as an Edge made since does. The same day the rule for closed curves was made one: over a range where the curves repeat, a place on the boundary at one end of the range is the place at the other, also for a closed curve with a node. The flat follows the same rule (section 1): a closed curve without nodes is taken from where it is first cut, and a crossing found at only one end of that range had ended only one of the two pieces that meet there; the other ended on the join at no place of its side, the Face grown across the join was not cut there, and a feature after the sketch failed with `Internal.Inconsistent`. Now the cuts at both ends of a whole period are one.
- 2026-12-22, the first flattening of the whole side of a lofted belly with the openings of a spout and a tail, which took 16 s in the browser when it was reported (2026-12-19-183835-2) and still 9.0 s after the decomposition had been made faster. After the first of its six grids each took five to seven steps of Newton, also the last ones, which start near their least. Traced step by step: the last steps moved the flat by up to 0.07 mm, but its shape, compared after the best rigid motion, by less than 0.001 mm. The solve held the turn of the flat by the neighbour of the middle control point, a lever of one span, which halves with every refinement. Now the lever is the longest the Face offers ("What holds the flat in the plane"), and a solve ends by the table above. Measured: 9.0 s to 3.2 s in the browser, 4.7 s to 1.6 s natively on one thread, 43 steps to 17. Which part does it: the longer lever alone takes 24 steps, a control point better held by the Face with the old lever 41, the end within a tenth of the accuracy with the old lever 22.
  - Checked: the 50 different solves of the 44 part tests with a Surface Sketch on Faces without joins between curved pieces and of the tests of the flattening, each also solved until it came to rest: the maps differ by at most 0.8 % of the accuracy, with the same largest strain to five digits. In one of them the two end on different grids, 0.1 % of the accuracy apart.
  - Rejected: ending by the length of a step alone. The band of a sphere in two halves then ended 5° short of its turn, with steps of 0.001 mm.
  - Rejected: steps without damping. On the grids after the first they moved the flat by more than a mm along directions in which E hardly changes, and took as many steps.
  - Rejected: going on with chord steps while each is a quarter of the one before: 2 % faster.
  - Not solved, but no longer at a limit: the band in two halves still crawls. It needed 58 steps in all before and needs 72 now; every variant tried came to the same least, after 51 to 183 steps, so the limit of 60 steps per solve cut off solves that converge, and is now 200. Taking the chord steps doubles its steps, since they lack the second-order correction of the joins; with joins they only decide the end. Measuring the damping by the strain alone, without the stiffness of the joins, does not help. The two part tests whose sketch lies on five joined Faces of a saddle end by the rule for joins and take 17 steps instead of 18, their flats the same to 10⁻⁹ mm.
