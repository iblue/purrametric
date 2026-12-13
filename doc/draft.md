# Draft

Status: signed off, built, except the cut-back of an undrafted neighbour tangent to a drafted Face. Where building corrected this document, the section concerned says so in a paragraph "Corrected while building".

This document specifies the feature Draft (in German "Formschräge", in the earlier application `draft`): Faces of a solid tilted to a draft angle against a pull direction, about the curve in which they cross a neutral plane. It is a local face operation; the rule it shares with Move Face and Dome, the decision of Edges and Vertices and the regularization are in [local-face-operations.md](local-face-operations.md). The draft of an extrusion is a different feature with the same Surface ([extrude-start-draft.md](extrude-start-draft.md), section 2).

## Goal

The Faces chosen are tilted so that the part can leave a mould along the pull direction: every drafted Face makes the draft angle with the pull, keeps its place where it crosses the neutral plane, and the part narrows along the pull. Every part of the earlier application with a `draft` opens with the shape it had there.

## Principle

**Rule: every drafted Face is replaced by the ruled Surface through its neutral curve whose rulings make the draft angle α with the pull direction d, each in the plane through its foot perpendicular to the neutral curve, leaning so that the part narrows along d. Everything else is the local operation.**

- **Neutral plane** P, and the **pull** d, a unit normal of P (section "Pull direction").
- **Neutral curve** N of a Face: where the rulings of its Surface, run on as lines, meet P. It lies in P and need not cross the Face itself: a Face above the neutral plane turns about a curve below it.
- **m(u)**: the unit vector in P perpendicular to N at N(u), pointing out of the material: the part in P of the normal the Face faces at the foot, normalized.
- **Drafted Surface**: T(u, v) = N(u) + v · (cos α · d − sin α · m(u)), with v the signed length along the ruling, positive along d. A point at v lies v · sin α further into the material than its foot N(u): the part narrows along d, on both sides of P.

**Its geometry.** ∂T/∂u = (1 − v · sin α · κ(u)) · N′(u), with κ the curvature of N, signed positive where N bends around the material. So the tangent plane is the same along a ruling: the Surface is developable, its normal constant along each ruling and at the angle α to P. It is regular where v · sin α · κ(u) ≠ 1: a boss of radius r narrows to its apex at v = r / sin α, a hole closes against the pull at v = −r / sin α. A drafted Surface that folds within what a Face needs fails with `SkinError::SurfaceEnds`, as an offset beyond a centre of curvature does.

**It is a Surface the kernel has.** T is the ruling at one foot carried along N by the frame of N in its plane: a `SweepSurface` of `pm-geometry` whose profile is that line, whose spine is N, whose direction is d and whose twist is 0 (its u runs along the ruling, its v along N). A curve parallel to N in a plane across d has the same frame and carries the same ruling to the same places, so the spine may as well be the profile of an Extrusion or the spine of an earlier draft, which the Surface of the Face already holds; a profile of a sweep need not pass through its spine. The fold of T is the fold of that sweep, and the proof that it does not fold over a region is the one every sweep has (`SweepMotion::plane_crossing`, three-valued). No new kind of Surface is needed.

**Special cases**, each exact and tested against the sweep at sample points: N a line gives a Plane; N a circle gives the Cone about the axis of the circle with the half opening angle α, its radius shrinking along d where the material lies inside the circle and growing where it lies outside.

**The map of the points.** The local operation needs the image of every point of the Face, not only its new Surface ([local-face-operations.md](local-face-operations.md#the-image-of-a-face)): **each ruling of the old Surface turns about its foot onto the ruling of T through that foot, and a point keeps its length along it.**

### Which Faces are drafted

**A Face is drafted when its Surface is ruled, its rulings meet P at one value of their parameter, and they lie in the planes perpendicular to the curve of their feet.** Then N is exact as the Surface defines it, also where P lies beside the Face (a ruling runs on as a line; no other Surface has a continuation that does not depend on how it is extended), and the map of the points is a map μ of the parameter plane as the local operation asks: T takes the parameter of the old Surface across the rulings, and along them the length from the foot.

| Surface of the Face | Rulings and feet | Drafted Surface | μ |
|---|---|---|---|
| Plane, not parallel to P | the lines of the Plane across the line in which it meets P | the Plane turned about that line, its frame turned with it rigidly | the identity |
| Cylinder, axis along d | its generators; the feet are its circle in P | the Cone about its axis through that circle, half opening angle α | u kept; v counted from P, in the sense in which the Cone widens |
| Cone, axis along d, whose half meets P off its apex | its generators; the feet are its circle in P | the Cone of half opening angle α through that circle | as for the Cylinder |
| Extrusion along d whose profile lies in a plane across d | its lines along d; the feet are its profile moved into P | the sweep of the ruling along the profile: a Plane where the profile is a line, a Cone where it is a circle | the axes exchanged (the sweep has u along the ruling), the length counted from P |
| the sweep of a line along a curve in a plane across d, without twist (a drafted Surface, pull along d) | its lines; the feet are its parameter line in P | the sweep of the new ruling along the same curve | the length along the ruling counted from P |
| Plane parallel to P | no ruling meets P | `Parameter.NoNeutralCurve` | – |
| Cone whose half does not reach P, or with its apex in P | no circle in P | `Parameter.NoNeutralCurve` | – |
| Cylinder, Cone, Extrusion or sweep of a line along another direction; an Extrusion along d whose profile lies in no plane across d | the rulings do not lie in the planes perpendicular to the curve of their feet, or their feet lie at no one value of the parameter | `Parameter.NotDraftable` | – |
| an Extrusion or a sweep whose curve is a rational NURBS curve or a curve on a Surface | as for its kind above | the sweep takes such a curve by its spine (`GeometricAlgorithmsCurve::spine`, built): a rational NURBS curve as it is, a curve on a Surface without its higher derivatives in closed form by its fit with its points and tangents held at both ends ([sweep.md](sweep.md), principle 6) | as for its kind above |
| Sphere, Torus, Nurbs, Blend, Loft, Guided Loft, Offset, any other Sweep | no rulings | `Parameter.NotDraftable` | – |

"Along d" means parallel to d in either sense. A Face already at the angle α is its own drafted Surface within the resolution, and the rule decides its Edges as images, without a case of its own. The rule itself (T through N) needs only N; the domain is what gives N and the map exactly.

**The angle is absolute.** The drafted Face makes α with the pull, whatever angle β it made before. The earlier application turned a Plane by α relative to its old position, so that it ended at β + α; for every other Surface it accepted only β = 0, where both agree. The translation maps the difference (section "Translation of old files").

### Pull direction

**Rule: the pull is the normal of the neutral plane that points to the side the part narrows towards: from a planar Face into the material, from a base plane or a construction plane along its normal; `flip` reverses it.** From a Face the part thus narrows away from it, which is how a Face at the parting line is used. A plane has no side of the material, so its normal decides.

(d, α) and (−d, −α) give the same Surface, so the angle lies in (0, π/2) and the flip chooses the side.

### Tangent propagation

**Rule: with `propagate`, the Faces drafted are the Faces chosen and every Face joined to them through a chain of Edges along which their Faces meet smoothly** (the smooth closure, [local-face-operations.md](local-face-operations.md#new-or-changed), item 7). It is taken anew at every regeneration from the Faces chosen, so it follows changes before the feature. A Face of the closure that cannot be drafted (a Face across the pull reached through a round, a Sphere) fails the feature with that Face; the closure is not cut down to what can be drafted. A blend in the closure is no Face to draft: it is taken out and built again (the paragraph on rounds below).

### Cases

The decision of every Edge and Vertex is the table of [local-face-operations.md](local-face-operations.md#edges-from-the-images-of-their-points). What it gives for the shapes of a draft:

| Situation | Result | From |
|---|---|---|
| a block on its bottom Face, the four sides drafted, neutral the bottom | a frustum; the bottom Edges stay, the top shrinks | images on P, sharp Edges at the top |
| the neutral plane at mid height | narrower above P, wider below it: the draft takes material away above and adds it below | the same rule for v < 0 |
| the neutral plane beside a Face (a boss on a plate, neutral the bottom of the plate) | the Face turns about a line outside it; its foot on the plate moves | the neutral curve of the rulings run on; sharp Edges all around |
| a boss (Cylinder) and a hole (Cylinder) | a Cone narrowing along d, a Cone widening along d | the side of the material in m |
| a Cylinder Face that runs all around, with two ring Edges | a Cone; the ring in P stays, the other is the closed branch of the Cone and its neighbour | image and sharp ring Edge |
| a side Plane tangent to a round, both drafted | a turned Plane tangent to a Cone along the turned ruling | images agree on the common ruling |
| a side drafted, its tangent round not | on the side of the neutral plane where the drafted Plane moves into the round, the round is cut back along a sharp Edge that leaves the parting Vertex along the parting Edge of the round (a corner of angle 0 on the round); on the side where it moves away from the round, `Operation.Offset.EdgeLost`. **Not built:** on both sides `Operation.Offset.EdgeLost` with the Edge today, since the skin cannot start the points of the new Edge where the images touch | [local-face-operations.md](local-face-operations.md#edges-from-the-images-of-their-points), the row of this case, which names the rule that would build it |
| a wall that runs into a hole or a boss beside it | the regularization: decomposition at the feature at inner Loops; the hole itself is not offset | [local-face-operations.md](local-face-operations.md#regularization) |
| the drafted walls around a top meet before the top, the top has three to five Edges | the top vanishes, the walls close over it | Faces that vanish ([hollow.md](hollow.md#faces-that-vanish)) |
| the same with a top of more Edges, or a drafted boss whose Cone closes below its top | by the rule the top vanishes; today `Operation.Offset.Collapses` or `SurfaceEnds` | [local-face-operations.md](local-face-operations.md#what-the-rule-gives-and-the-skin-does-not-build) |
| a drafted concave spline wall whose radius ends within the Face | `Operation.Offset.SurfaceEnds` | the fold of the drafted Surface |
| a neighbour that runs out partly (a chamfer narrowed to nothing) | `Operation.Offset.Collapses` until the skin builds it | the same table |
| Faces of several Bodies | each Body drafted; one failure leaves all as they were | one plan, then the Bodies replaced |

**A round that is a blend, and one that is not.** The two rows of a round above speak of a Face tangent to a side that is a Face like any other: the Cylinder of an arc in an extruded profile. Such a Face is drafted with its side into a Cone, or cut back where it stays, as the rows say. A round or a chamfer that a Fillet or a Chamfer made is no such Face: the Body records it as a blend, and the rule of [local-face-operations.md](local-face-operations.md#rounds-and-chamfers) holds for it under every local operation. It is taken out, the Faces are drafted on the sharp solid, and it is built again between the drafted side and its other support, with its radius. Chosen with `propagate` or not, its own image is not applied (rule 2 there): a fillet stays a fillet of its radius, tangent to the drafted side, and does not become a Cone. This is what the user stated for Move Face, and it is one rule for every local operation. It is built with that section, in `OperationsWorld::local_operation`, which `draft_faces` calls with the drafted images of the chosen Faces that are no blends; nothing of it is a rule of Draft. Built up to step 3 of the stages there: a round of a constant circle or conic and a chamfer between two supports, also a ring, and a round with a course along an open run or around a closed one are taken out and built again; a corner or an end Face in the way is `Operation.Offset.BlendInTheWay`. Every chosen Face a blend: `Parameter.OnlyBlends`.

## Feature definition

**Parameters.**

| Parameter | Type | Meaning | Valid |
|---|---|---|---|
| `neutral` | `PlaneChoice` | a base plane, or a reference to a planar Face or a construction plane | resolves (`Need::One`); a Face is planar |
| `faces` | `Vec<Reference>` | the Faces to draft | at least one (precondition of the constructor); each resolves (`Need::Many`) to Faces of solids |
| `angle` | `f64`, rad | the draft angle | in (0, π/2), both ends excluded |
| `flip` | `bool` | reverses the pull | – |
| `propagate` | `bool` | drafts the smooth closure of the Faces | – |

A new feature on the page: the neutral plane Top, the selected Faces of solids, `angle` = `DEFAULT_DRAFT_ANGLE` (3°, the default of the earlier application, which its users are used to), `flip` and `propagate` off.

*Corrected while building:* this said "no neutral plane". A `PlaneChoice` always holds a plane, and the UI starts every choice of a plane at its default plane, Top (`DEFAULT_PLANE_CHOICE`). The field of the neutral plane is the first of the page, so the first pick replaces it, and the page is complete with one Face (section "UI").

**Header and token.** `DraftFeature` in `pm-features`, module `draft`, with a `FeatureHeader` (name `Draft n` from `Part::new_feature_name(Token::Draft)`; the token exists, value 17, unused so far) and `Feature::Draft`.

**Regeneration.** Resolve the neutral plane (`PlaneChoice::chosen`) and the pull; resolve the Faces, take their smooth closure with `propagate`; group them by Body; per Body the image of each Face that is no blend, then `local_operation` with the chosen Faces and those images, the identity elsewhere; each new Body replaces the old under its name. All Bodies are planned before the first is replaced.

**Names.** Every Face keeps its name, a step Face is `Side(Edge)`, new Edges and Vertices get their names from the namer ([local-face-operations.md](local-face-operations.md#one-plan-then-the-body-replaced)).

**Suppression and rollback.** Suppressed or rolled back, the feature does nothing; since the drafted Faces keep their names, the references of later features resolve with and without it.

**As a seed of a pattern or a mirror** ([pattern.md](pattern.md), sections 8 and 17): the Faces are replaced by those of the instance where an earlier seed feature made them (rule 2), and so is a neutral Face; a base plane or a construction plane outside the seed stays where it is and is solved anew (rule 3), and with it the pull. Under a reflection nothing is reversed: a neutral Face takes its side of the material along, and a construction plane that is a seed gets the reflected normal (section 14 there). Where the plane stays and the reflection reverses the pull (a mirror at the neutral plane itself), the instance is therefore drafted along the pull of the seed and is not its mirror image, as an end up to a Face is solved anew for an instance; whoever wants the image mirrors the Body. Like a Fillet, a Draft is patterned only together with the feature that makes its Faces.

**The angle as a number.** The angle is the number `FeatureParameter::Draft` of the feature, an angle, which a variable of the part can drive ([variables.md](variables.md)): the page enters it as every number field does, and the feature lists it in `Feature::parameters`.

**Protocol and file.** `FeatureSpec::Draft { neutral, faces, angle, flip, propagate }` in `pm-protocol` (types generated for the UI); `FeatureFile::Draft { name, suppressed, drivers, neutral: PlaneChoiceFile, faces, angle, flip, propagate }` in `pm-api`, with `drivers` written only where there are any and `flip` and `propagate` only when true.

## Algorithm

1. **The plane.** `ChosenPlane` of `neutral`; d = its normal, negated for a Face, negated again with `flip`.
2. **The Faces.** The resolved Faces; with `propagate` their smooth closure.
3. **The images.** Per Face, by the table of Faces: the parameter at which its rulings meet P, the ruling at one foot turned to α on the side of the material (from the facing of the Face), and the drafted Surface as the sweep of that ruling along the curve the old rulings are carried along (the neutral line of a Plane, the circle of a Cylinder or a Cone, the profile of an Extrusion, the spine of a sweep); then `FaceImage::onto(T, μ)`. A Face outside the table is refused with its name.
4. **The operation.** Per Body `OperationsWorld::draft_faces(body, faces, &Draft, name)`, which calls `local_operation` with the chosen Faces and the images of those that are no blends. The plan proves the base Surface of every image onto another Surface over the box its Face needs (`Surface::is_proven_regular_over`: for a sweep `SweepMotion::plane_crossing` of the piece of the ruling over the part of the spine; a Plane needs no proof, a Cone ends at its apex) and fails with `SurfaceEnds` otherwise; the room around that box is taken only where it is proven as well.
5. **The swap.** The new Bodies replace the old ones under their names.

**Reused.** `SweepSurface`, `SweepMotion::new` and `SweepMotion::plane_crossing` (`pm-geometry`); `GeometricAlgorithmsCurve::sweep_along`, which chooses the analytic Surface of a curve carried along a spine, and the forms of a line it is extended by: a Plane along a straight spine, and along a circular one what `revolve` in `pm-geometric-algorithms` gives for the line about the axis of the circle where the side lines of the turn run along u, a Cone or a Cylinder; the local operation; `PlaneChoice`, `ChosenPlane`; the smooth closure.

**New or changed functions.**

| Function | Crate, module | What it does |
|---|---|---|
| `GeometricAlgorithmsCurve::sweep_along` gains the forms of a line | `pm-geometric-algorithms` | a line carried without twist along a straight spine sweeps a Plane; along a circular spine whose frame lies across its direction, what `revolve` gives for that line about the axis of the circle where that is a Cone or a Cylinder; a sweep Surface otherwise. Today it knows the forms of a circle about its spine (Cylinder, Torus). It is the one place that chooses these forms; the Sweep feature gains them too |
| `GeometricAlgorithmsSurface::drafted(&self, region, &Draft, outside, tol)` → `Result<(Surface, Frame2), DraftRefusal>` | `pm-geometric-algorithms`, the lowest crate that knows `sweep_along` | the drafted Surface of a Surface over the box `region` of its Face and μ by the table of Faces; `Draft` holds a point of the plane, the pull and the angle, `outside` the side of the material (the facing of the Face); `DraftRefusal::NoNeutralCurve` or `NotDraftable`, the latter also for a curve on a Surface whose fit fails. A method of the Surface, because the table is a property of its kind |
| `OperationsWorld::draft_faces(body, faces, &Draft, name)` | `pm-operations`, new module `draft` | the images of the Faces that are no blends and the local operation (`local_operation`, with the blends among the Faces taken out and built again); `DraftError { NoNeutralCurve(FaceId), NotDraftable(FaceId), Offset(LocalOperationError) }` |
| `DraftFeature` | `pm-features`, new module `draft` | parameters, references, regeneration, the mapping of `DraftError` |

No Surface is added to `pm-geometry`. The same `sweep_along` gives the sides of a drafted extrusion over ellipses and splines, which `drafted.rs` refuses today for want of a Surface of constant draft over such a curve ([extrude-start-draft.md](extrude-start-draft.md), open points); that is a stage of the extrude, not of this feature.

*Corrected while building:* this named the Plane among the forms about a circle. A line across the axis turns into a Plane, but on that Plane the side lines of the turn are circles, not lines along u as `SweptAlong` describes them; such a line stays a sweep Surface. No Face of the table reaches it: a drafted ruling makes the angle α with the axis, never a right angle.

The operation records no steps of its own in the trace: its steps are those of the skin, which records none yet. So it has no walkthrough and no catalog in `kernel/walkthroughs/`; they come with the steps of the skin, for every local operation at once.

**Tolerances.**

| Decision | Kind | Function and tolerance | `Within` |
|---|---|---|---|
| a Plane is parallel to P | direction, lever the diagonal of the box of the Face | `n.is_parallel_within(d, size, LINEAR_RESOLUTION)` | – (yes or no): parallel gives `NoNeutralCurve` |
| an axis or an extrusion direction lies along d; a profile lies in a plane across d | direction, the same lever | `axis.is_parallel_within(d, size, LINEAR_RESOLUTION)`; the plane of the profile by `Curve::plane` within the linear resolution | – |
| the angle lies in (0, π/2) | a parameter as given | `ParameterError::check_draft_angle`, shared with the draft of an extrusion: `compare_exact` with the reason that the ends are excluded, and an angle that is not finite refused | – |
| the circle of a Cone in P has a radius | length: the radius of the Cone at P | `classify(radius, LINEAR_RESOLUTION)` | `NoNeutralCurve`: within the resolution of the apex there is no circle |
| the drafted Surface folds within the box of the Face | the proof of the sweep | `SweepMotion::plane_crossing` with the linear resolution | anything but `Forward` fails with `SurfaceEnds`: a regular Surface is not proven |
| a Face is already at α | none: no special case; its drafted Surface equals the old one within the resolution, and the rule decides its Edges as images | – | – |
| images and normals of Edges | the shared rule | [local-face-operations.md](local-face-operations.md#tolerances) | – |

## Contracts

| Error | Data | When |
|---|---|---|
| `Reference` | the index | the neutral plane or a Face does not resolve |
| `Parameter.NotPlanarFace` | the Face | the neutral Face is not planar |
| `Parameter.DraftAngleOutOfRange` | the angle | the angle is not in (0, π/2) |
| `Parameter.NotSolid` | the Body | a Face of a sheet |
| `Parameter.NoNeutralCurve` (new) | the Face | the rulings of the Face do not meet the neutral plane |
| `Parameter.NotDraftable` (new) | the Face | its Surface is outside the table of Faces |
| `Operation.Offset.*` | the objects of the skin | the local operation fails ([local-face-operations.md](local-face-operations.md#contracts)) |
| `Operation.Boolean.*` | – | the Boolean of a decomposition fails |

The two new codes carry the name of the Face, so that the UI marks it. The operation errors carry `OperationKind::OffsetSolid`, as for every local operation.

## Costs

Those of the local operation ([local-face-operations.md](local-face-operations.md#costs)), plus per drafted Face its feet and its drafted Surface, O(1): a sweep holds its ruling and its spine and fits nothing. An evaluation of a sweep costs one evaluation of its spine with the derivatives one order higher than asked and a few vector operations (O(1) on a line and a circle, a lookup and a polynomial on an ellipse or a NURBS curve); a Plane and a Cone cost what they always cost. The proof of a sweep over the box of a Face costs a few cells of interval arithmetic per span of the spine. The smooth closure costs O(Lanes of the Faces reached).

## UI

- **Module** `app/packages/ui/src/features/draft-feature.tsx`, `DRAFT_FEATURE`, registered in `features/registry.ts`; group `modify`, on the features tab.
- **Page** (section `draft.section`): the neutral plane (`planeChoiceField`: base plane, planar Face or construction plane, hint `draft.neutralHint`); the Faces to draft (`SelectionBox`, kind `face`, only Faces of solids, hint `draft.facesHint`); the draft angle (`MeasureField`, unit angle, `draft.angle`, marked invalid on `Parameter.DraftAngleOutOfRange`); the reversal of the pull (`DirectionToggle`, `draft.reversePull`); along tangent (`CheckField`, `draft.propagate`).
- **Preview:** the ghost preview with its modes, as Hollow (`ghostPreview`). An arrow of the pull on the neutral plane is a later addition, drawn from a direction the kernel reports, because the UI computes no geometry.
- **Complete** when at least one Face is chosen; the neutral plane always is (section "Feature definition").
- **Collision.** The draft analysis uses the command id `draft` and the keys `command.draft`, `tip.draft` and `draft.*` (`draft.pull`, `draft.angle`, …). They are renamed to `draftAnalysis` (`command.draftAnalysis`, `tip.draftAnalysis`, `draftAnalysis.*`), so that the feature gets `draft` as Hollow has `hollow`.

**i18n keys** (the English texts; the German dictionary gets its entries when the feature is built):

| Key | Text |
|---|---|
| `tip.draft` | Tilt faces of a solid to a draft angle against a pull direction, about where they cross a neutral plane. |
| `draft.section` | Draft |
| `draft.neutral` | Neutral plane |
| `draft.neutralHint` | Pick a planar face or a plane. The faces keep their size where they cross it. |
| `draft.faces` | Faces to draft |
| `draft.facesHint` | Pick faces of solids. |
| `draft.angle` | Draft angle |
| `draft.reversePull` | Reverse pull direction |
| `draft.propagate` | Along tangent |
| `error.Parameter.NoNeutralCurve` | {o0} does not reach the neutral plane: there is nothing to tilt it about. |
| `error.Parameter.NotDraftable` | {o0} cannot be drafted: only planes and cylinders, cones and extruded faces along the pull direction can be. |

`token.Draft` exists.

## Translation of old files

The translator of old part files (`pm-fwpart`) gets `"draft" => self.draft(f)`. Every field:

| Old field | In the earlier application | Translated |
|---|---|---|
| `id`, `name`, `num`, `suppressed`, the document's `rollback` | key, display name, number, suppression, rollback | as for every feature: a suppressed one is left out, the features of the kernel made from it are kept under the `id`, the kernel names them by their token |
| `neutral` `{kind: "std" \| "feature" \| "face", id}` | the neutral plane | `Builder::plane_choice`, which gives the `PlaneChoice` and whether its normal runs against the old one (`turned`, only the old top plane) |
| `faces` | names of Faces | `Builder::faces` per name, by the points of the block `located` |
| `angle` | degrees, relative to each Face, default 0 | radians, made absolute per Face (below). An expression of variables ([variables.md](variables.md)) drives the angle where it needs no mapping: where every Face stands upright to the pull (β = 0), the one Draft takes the old angle, and its expression, composed as `-(…)` where the Draft takes the old angle negated. Where Faces lean, the angle of each Draft is the old one plus a measured lean, which is no expression of the old angle: `Unsupported` |
| `flip` | reverses the pull | `flip` = old `flip` XOR `turned` |
| `propagate` | the closure by the normals at the middle of each Edge | `propagate` |

**The pull.** The old pull was the old plane normal, negated for a Face and with `flip`. The new rule is the same with the new normal, which differs only for the old top plane; hence the XOR with `turned`.

**The angle.** Per Face let β be the angle by which its outward normal n leans towards the old pull p, β = atan2(n · p, \|n × p\|), from the normal of the Face of the kernel at a point inside it, which is that of the old Face. The old result is the Face at β + α_old; the new feature needs it as its absolute angle. Where \|β\| times the diagonal of the Face is within the linear resolution for every Face (all Cylinders and extrusions, which the old code required to be along the pull, and every side of an extrusion), one Draft with α = α_old. Otherwise the translator takes the smooth closure itself, groups the Faces by β + α_old (two angles are one where they agree within the linear resolution over the diagonal of the Face), and writes one Draft per group without `propagate`, in the order of first appearance; the angle of a group is written as the pair of pull and angle in (0, π/2) that gives its Surface: the Face runs along cos γ · d − sin γ · m, a line that γ ± π gives as well and the reversed pull with −γ, so γ is reduced into (−π/2, π/2) and a negative angle gets the pull reversed and its magnitude; a group at 0 or at a right angle within that tolerance is not translated (`TranslationError::Unsupported`). An angle the old regeneration refused (\|α_old\| outside (0, π/2)) and a neutral Face that is not planar give no pull to measure β against; the draft is then written as it stands, and the kernel refuses it as the old regeneration did. A draft without a neutral plane or without Faces is not translated (`TranslationError::Query`). The drafted Surface of a Face depends on its own Surface, the plane, the pull and the angle only, so the drafts in sequence end on the Surfaces one draft would give them, and the Edges between the groups are the same. Several old parts draft the same Faces twice (`draft-consumes-neighbour-seq-230`, `-336`, `-484`); the second draft there is relative to the first, and the rule above covers it.

*Corrected while building:* this took β from the normals in the block `located`. That block holds normals only for the Faces the old feature names, not for those of the smooth closure, which the translator takes in the state of the kernel; the Faces of the kernel at those points have the same normals. And it named only negative angles; the reduction by half turns is the principle that gives that case and the one beyond a right angle.

**Old errors.** A feature the old regeneration failed is suppressed by the translator when features follow it, so new behaviour there changes no old shape. For comparison:

| Old code | New |
|---|---|
| `NoFaces` | precondition of the constructor; the translator writes no feature |
| `MissingReference` | `Reference` |
| `InvalidValue` (angle) | `Parameter.DraftAngleOutOfRange` |
| `FaceNotPlanar` | `Parameter.NotPlanarFace` |
| `DraftParallelFace` | `Parameter.NoNeutralCurve` |
| `DraftAxisNotParallel`, `DraftUnsupported` | `Parameter.NotDraftable` (a Cone along d is now drafted) |
| `DraftTangentFaces` | none: the rule decides the Edge |
| `DraftTooLarge`, `DraftFailed` | `Operation.Offset.*` |

Where the old draft found that the topology did not keep, it cut planar drafts that only take material away as wedges with Booleans. This kernel has no such second construction; those parts depend on the skin ([local-face-operations.md](local-face-operations.md#what-the-rule-gives-and-the-skin-does-not-build)).

## Tests

**Unit tests** (`pm-geometric-algorithms`): the forms of a line in `sweep_along`, each against the sweep Surface of the same line at sample points (the special cases against the general case); `drafted` for every row of the table of Faces and both senses of d: the image of the old point at (u, v) is T(μ(u, v)), a point on N is its own image, a point off N keeps its length along its ruling, and the normal of T is constant along a ruling at the angle α to P; the fold of a Cone at v = r / sin α and of a sweep over an ellipse where its radius of curvature ends.

**Operation tests** (`pm-operations`, module `draft`), volumes by hand:

| Case | Expected |
|---|---|
| block 40 × 40 × 20 on the bottom, sides drafted 5°, neutral the bottom, pull up | frustum, the top 40 − 40 tan 5° = 36.50045 wide, volume 29282.008 |
| the same, pull down | widening, the top 43.49955 wide, volume 34881.283 |
| block 40 × 40 × 20 with a through hole Ø10, the hole drafted 5°, pull up | the hole widens to Ø13.49955 at the top, volume 29815.372 |
| boss Cylinder r 10, height 20, drafted 3°, neutral its foot | Cone frustum, top radius 8.95184, volume 5647.619 |
| the block, neutral plane at mid height | the bottom 41.74977 wide, the top 38.25023; volume 32000 + (8000 / 3) tan² 5° = 32020.411 |
| block with a vertical round of the profile, side and round drafted with `propagate` | turned Plane tangent to a Cone, one Body, the round still smooth |
| block 40 × 40 × 20 whose vertical Edge a blend rounds by 5, both sides and the round drafted 3°, neutral the bottom, pull up | the round built again with its radius between the drafted sides, still a blend under its name: the sharp frustum 31168.800 less the round, 31061.889 |
| the same with only the blend drafted | `OnlyBlends` |
| the same block, R 5, only the side beside the round drafted 3°, neutral the bottom, pull up | the round cut back along a sharp Edge from the parting Vertex to the point at the top that lies √(2 · 5 · 20 tan 3° − (20 tan 3°)²) = 3.06316 beside the old Edge, across it; one valid Body |
| the same with the round drafted and the side not | `EdgeLost` with the Edge between them |
| a wall extruded from a spline, drafted 3° | the sweep of the ruling; volume against the integral of the offset profile by hand |
| the block drafted twice, 5° then 3° | the Body of one draft of 3°: the angle is absolute |
| a Face parallel to the neutral plane | `NoNeutralCurve` with the Face |
| a sphere Face | `NotDraftable` with the Face |
| a block 10 × 10 × 20, its sides drafted 20°, neutral the bottom | the walls meet at the height 5 / tan 20° = 13.73739, below the top, which vanishes: a pyramid of four triangular walls, volume 457.913 |

**Part tests** (`kernel/parts/draft`): the cases above as parts, and the translated parts of the earlier application (`earlier-<name>`), each with the earlier volume in its description: the fixtures `draft-consumes-neighbour-seq-30` (2834.952603), `-228` (29486.668231), `-230` (26310.497262), `-336` (27547.132023), `-484` (22749.230161), `-54` and `-206` (with their later features failing in the earlier application, as recorded), `grip-half-drafted-along-x` (18875.68), `rib-across-dome-key-opening` (168536.283), `shell-cbore-past-drafted-wall` (10761.61), `shell-lofted-handle-widened-133134` (57831.09); the tutorial parts `tut-draftCyl`, `tut-draftRounded`, `tut-draftSpline` (the sweep of a ruling), `tut-housing`; and the parts of its users with drafts, `hair-dryer-shell-left`, `hair-dryer-shell-right`, `js-base-top`, `js-base-plate`, `js-handle-left`, `js-throttle-grip`, `js-throttle-lever`. The parts of its folder `hard-bugs/draft-consumes-neighbour` (`seq-42`, `-110`, `-186`, `-269`) are expected to fail with `Operation.Offset.Collapses` until the skin builds what they need.

*Built so far:* the unit and operation tests above but the cut-back (it is not built); tests of the feature, of the session and the file of `pm-api` and of the page; and the translation on small old parts written in the tests of `fwpart` (upright sides, the old top plane, relative angles made absolute with both signs, two groups, propagation against the Faces listed, the refusals). The part tests of `kernel/parts/draft`: the block narrowing, widening, about its middle, drafted twice, the pyramid, the top without a neutral curve, the hole, the boss, a side and its fillet along tangent (the fillet built again with its radius), and a fillet alone (`Parameter.OnlyBlends`). Not parts yet: the spline wall and the sphere, which the operation tests hold. Not run: the translated parts of the earlier application; their files have no block `located`, which the translation needs, until the earlier code base writes it into them.

**Comparison checks** (for the user to run; none run here):

| # | Part and feature | Measure | Decides |
|---|---|---|---|
| S1 | block 40 × 40 × 20 whose one side leans 10° inward towards the top; Draft of that side 5°, neutral the bottom Face | the angle of the side to the pull: 5° (absolute) or 15° (relative); and with the side leaning 10° outward | absolute or relative angle |
| S2 | block 40 × 40 × 20; Draft of the four sides 5°, neutral the bottom Face, no reverse | the area of the top Face: 1332.283 (narrows away from the Face, into the material) or 1892.211 (along its outward normal) | the default pull from a Face |
| S3 | block 40 × 40 × 20 with one vertical Edge rounded R5; Draft 3° of one side next to the round only, without propagation, with the pull to either side | builds (the round cut back, volume and the Edges at the parting Vertex), or the error | a drafted Face beside an undrafted tangent one |
| S4 | block with a through hole Ø10; Draft 5° of the hole, neutral the bottom | the top diameter: 13.49955 expected | the side of the material at holes |
| S5 | a wall extruded from a spline, drafted 3° | volume against ours | the sweep of the ruling |
| S6 | a Face of a sphere, a torus, a free-form Face and a Cylinder whose axis leans 20° against the pull, each crossed by the neutral plane | builds or refuses; if it builds, what Surface | the domain: `NotDraftable` |
| S7 | the block of S2 with a draft, mirrored with the draft as a seed, at a plane along the pull and at the neutral plane | which way the mirrored instance narrows | the rows in [pattern.md](pattern.md), sections 8 and 17 |
| S8 | boss Cylinder r 10, height 20, drafted 30° (it closes at the height 17.32) | a cone up to its apex, or the error | a Face that vanishes at a ring Edge |

## Open points

Decided at the sign-off:

1. **The angle is absolute**: it is what a draft angle means for the mould (the angle a draft analysis checks), it is defined from the neutral curve alone.
2. **The pull from a Face points into the material**, as the earlier application did.
3. **Faces outside the table are `NotDraftable`**.
4. **Other draft types** (parting line, step draft) are not part of this feature. A parting line draft is the same rule with the parting Edges as the neutral curve.

Opened after the sign-off:

5. **A round in the smooth closure is drafted where it is a Face like any other and built again where it is a blend** (section "Which Faces are drafted", the paragraph on rounds). The Cylinder of an arc of the profile becomes a Cone with its side; the round of a Fillet is taken out and built again between the drafted side and its other support ([local-face-operations.md](local-face-operations.md#rounds-and-chamfers), rule 2).

## Links

Linked from [extrude-start-draft.md](extrude-start-draft.md) (open point "Draft over ellipses and splines"), [sweep.md](sweep.md) (the forms of a line in `sweep_along`), [pattern.md](pattern.md) (sections 8 and 17, the rows of Draft), [offset-surface.md](offset-surface.md) (the offset of a drafted Surface), [hollow.md](hollow.md), [local-face-operations.md](local-face-operations.md) and `README.md`. The row of Dome in pattern.md comes with Dome.
