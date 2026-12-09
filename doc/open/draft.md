# Draft

Status: draft, not signed off.

This document specifies the feature Draft (in German "Formschräge", in the earlier application `draft`): Faces of a solid tilted to a draft angle against a pull direction, about the curve in which they cross a neutral plane. It is a local face operation; the rule it shares with Move Face and Dome, the decision of Edges and Vertices and the regularization are in [local-face-operations.md](local-face-operations.md). The draft of an extrusion is a different feature with the same Surface ([extrude-start-draft.md](../extrude-start-draft.md), section 2).

## Goal

The Faces chosen are tilted so that the part can leave a mould along the pull direction: every drafted Face makes the draft angle with the pull, keeps its place where it crosses the neutral plane, and the part narrows along the pull. Every part of the earlier application with a `draft` opens with the shape it had there.

## Principle

**Rule: every drafted Face is replaced by the ruled Surface through its neutral curve whose rulings make the draft angle α with the pull direction d, each in the plane through its foot perpendicular to the neutral curve, leaning so that the part narrows along d. Everything else is the local operation.**

The terms:

- **Neutral plane** P, and the **pull** d, a unit normal of P (section "Pull direction").
- **Neutral curve** N of a Face: where its Surface, run on along its rulings, meets P. It lies in P and need not cross the Face itself: a Face above the neutral plane turns about a curve below it.
- **m(u)**: the unit vector in P perpendicular to N at N(u), pointing out of the material (the side the Face faces).
- **Drafted Surface**: T(u, v) = N(u) + v · (cos α · d − sin α · m(u)), with v the signed length along the ruling, positive along d. A point at v lies v · sin α further into the material than its foot N(u): the part narrows along d, on both sides of P.

**Its geometry.** ∂T/∂u = (1 − v · sin α · κ(u)) · N′(u), with κ the curvature of N, signed positive where N bends around the material. So the tangent plane is the same along a ruling: the Surface is developable, its normal constant along each ruling. It is regular where v · sin α · κ(u) ≠ 1: a boss of radius r narrows to its apex at v = r / sin α, a hole closes against the pull at v = −r / sin α. A drafted Surface that folds within what a Face needs fails with `SkinError::SurfaceEnds`, as an offset beyond a centre of curvature does.

**Special cases**, each exact and tested against the general Surface at sample points: N a line gives a Plane; N a circle gives the Cone about the axis of the circle with the half opening angle α, its radius shrinking along d where the material lies inside the circle and growing where it lies outside.

### Which Faces are drafted

**A Face is drafted when its Surface is ruled in the planes perpendicular to its neutral curve**: then each old ruling turns about its foot on N, keeping the length along it, and the map is one of the table of images ([local-face-operations.md](local-face-operations.md#the-image-of-a-face)).

**T in the parameters of the old Surface.** That table needs the image of the old point at (u, v) to be T((u, v) + s) for one shift s. A Plane is turned about its neutral line as a rigid body, its frame with it, so its parameters stay (s = 0, the row of rigid motions). Every other Surface of the table below has its rulings as parameter lines and the neutral curve as the parameter line across them, exact as a Curve on the Surface; T is built over that Curve with the parameter of the old Surface along the ruling, in its sense, so that s is the shift that puts the foot of each ruling at 0.

| Surface of the Face | Neutral curve | Drafted Surface |
|---|---|---|
| Plane, not parallel to P | the line in which it meets P | Plane, turned about that line |
| Cylinder, axis along d | circle | Cone |
| Cone, axis along d | circle | Cone of half opening angle α |
| Extrusion along d | its profile moved into P | Drafted (Plane or Cone where the profile is a line or a circle) |
| Drafted, pull along d | its parameter line in P | Drafted |
| Plane parallel to P | none | `Parameter.NoNeutralCurve` |
| Cylinder, Cone, Extrusion or Drafted along another direction | its rulings do not lie in the planes perpendicular to N | `Parameter.NotDraftable` |
| Sphere, Torus, free-form (Nurbs, Blend, Sweep, Loft, Offset) | no rulings | `Parameter.NotDraftable` |

"Along d" means parallel to d in either sense. A Face already at the angle α is its own drafted Surface within the resolution, and the rule decides its Edges as images, without a case of its own.

**The angle is absolute.** The drafted Face makes α with the pull, whatever angle β it made before. The earlier application turned a Plane by α relative to its old position, so that it ended at β + α; for every other Surface it accepted only β = 0, where both agree. The translation maps the difference (section "Translation of old files").

### Pull direction

**Rule: the pull is the normal of the neutral plane that points to the side the part narrows towards: from a planar Face into the material, from a base plane or a construction plane along its normal; `flip` reverses it.** From a Face the part thus narrows away from it, which is how a Face at the parting line is used. A plane has no side of the material, so its normal decides.

(d, α) and (−d, −α) give the same Surface, so the angle lies in (0, π/2) and the flip chooses the side.

### Tangent propagation

**Rule: with `propagate`, the Faces drafted are the Faces chosen and every Face joined to them through a chain of Edges along which their Faces meet smoothly** (the smooth closure, [local-face-operations.md](local-face-operations.md#new-or-changed), item 5). It is taken anew at every regeneration from the Faces chosen, so it follows changes before the feature.

### Cases

The decision of every Edge and Vertex is the table of [local-face-operations.md](local-face-operations.md#edges-from-the-images-of-their-points). What it gives for the shapes of a draft:

| Situation | Result | From |
|---|---|---|
| a block on its bottom face, the four sides drafted, neutral the bottom | a frustum; the bottom Edges stay, the top shrinks | images on P, sharp Edges at the top |
| the neutral plane at mid height | narrower above P, wider below it | the same rule for v < 0 |
| the neutral plane beside a Face | the Face turns about a line outside it | the neutral curve of the Surface run on |
| a boss (Cylinder) and a hole (Cylinder) | a Cone narrowing along d, a Cone widening along d | the side of the material in m |
| a side Plane tangent to a round, both drafted | a turned Plane tangent to a Cone along the turned ruling | images agree on the common ruling |
| a side drafted, its tangent round not | a sharp Edge with a tangent end on P, failing where the two part | open point 3 |
| a wall that runs into a hole or a boss beside it | the regularization: decomposition at the feature at inner Loops | [local-face-operations.md](local-face-operations.md#regularization) |
| the walls of a drafted loop meet before the top | the top vanishes, the walls close over it | Faces that vanish ([hollow.md](../hollow.md#faces-that-vanish)) |
| a drafted concave spline wall whose radius ends within the Face | `Operation.Offset.SurfaceEnds` | the fold of the drafted Surface |
| a neighbour that runs out partly (a chamfer narrowed to nothing) | `Operation.Offset.Collapses` until the skin builds it | [local-face-operations.md](local-face-operations.md#open-points), item 1 |

## Feature definition

**Parameters.**

| Parameter | Type | Meaning | Valid |
|---|---|---|---|
| `neutral` | `PlaneChoice` | a base plane, or a reference to a planar Face or a construction plane | resolves (`Need::One`); a Face is planar |
| `faces` | `Vec<Reference>` | the Faces to draft | at least one (precondition of the constructor); each resolves (`Need::Many`) to Faces of solids |
| `angle` | `f64`, rad | the draft angle | in (0, π/2), both ends excluded |
| `flip` | `bool` | reverses the pull | – |
| `propagate` | `bool` | drafts the smooth closure of the Faces | – |

A new feature on the page: no neutral plane, no Faces, `angle` = `DEFAULT_DRAFT_ANGLE` (3°, the default of the earlier application, which its users are used to), `flip` and `propagate` off.

**Header and token.** `DraftFeature` in `pm-features`, module `draft`, with a `FeatureHeader` (name `Draft n` from `Part::new_feature_name(Token::Draft)`; the token exists, value 17, unused so far) and `Feature::Draft`.

**Regeneration.** Resolve the neutral plane (`PlaneChoice::chosen`) and the pull; resolve the Faces, take their smooth closure with `propagate`; group them by Body; per Body the drafted Surface and shift of each Face, then `offset_solid` with those images and the identity elsewhere; each new Body replaces the old under its name. All Bodies are planned before the first is replaced.

**Names.** Every Face keeps its name, a step Face is `Side(Edge)`, new Edges and Vertices get their names from the namer ([local-face-operations.md](local-face-operations.md#one-plan-then-one-new-body)).

**Suppression and rollback.** Suppressed or rolled back, the feature does nothing; since the drafted Faces keep their names, the references of later features resolve with and without it.

**Protocol and file.** `FeatureSpec::Draft { neutral, faces, angle, flip, propagate }` in `pm-protocol` (types generated for the UI); `FeatureFile::Draft { name, suppressed, neutral: PlaneChoiceFile, faces, angle, flip, propagate }` in `pm-api`, with `flip` and `propagate` written only when true.

## Algorithm

1. **The plane.** `ChosenPlane` of `neutral`; d = its normal, negated for a Face, negated again with `flip`.
2. **The Faces.** The resolved Faces; with `propagate` their smooth closure (`FaceAlgorithmsBodyRef::smooth_closure`).
3. **The images.** Per Face `surface.drafted(plane, d, α, side, size, LINEAR_RESOLUTION)` → `FaceImage::onto(T, s)`, or the refusal, which names the Face; `side` is the side of the material, from the facing of the Face.
4. **The operation.** Per Body `OperationsWorld::draft_faces(faces, plane, d, α)`, which calls `offset_solid` with the images.
5. **The swap.** The new Bodies replace the old ones under their names.

**New functions.**

| Function | Crate, module | What it does |
|---|---|---|
| `Surface::Drafted(Arc<DraftedSurface>)`, `DraftedSurface` | `pm-geometry`, new module `drafted_surface` | the drafted Surface T over a Curve in a plane: evaluation, derivatives, normal, projection, its domain up to the fold, and the contract of a procedural Surface ([offset-surface.md](../offset-surface.md)) |
| `Surface::drafted_over(curve, d, α, side, ruling)` | `pm-geometry` | the drafted Surface over a planar Curve: Plane for a line, Cone for a circle, `Drafted` otherwise; u the parameter of the Curve, v the parameter along the ruling as `ruling` gives its sense and unit; the one place that decides these special cases, used by the draft of an extrusion as well |
| `Surface::drafted(&self, plane, d, α, side, size, tol)` → `Result<(Surface, Vec2), DraftRefusal>` | `pm-geometry` | the draft of a Surface by the table of Faces above: a Plane turned rigidly about its neutral line; otherwise its neutral curve as a parameter line, `drafted_over` of it and the shift; `DraftRefusal::NoSection` or `NotRuled`. A method of the Surface, because it is an exact construction per kind |
| `OperationsWorld::draft_faces(faces, plane, d, α)` | `pm-operations`, new module `draft` | the images of the Faces and the local operation; `DraftError { NoNeutralCurve(FaceId), NotDraftable(FaceId), Offset(SolidOffsetError) }` |
| `DraftFeature` | `pm-features`, new module `draft` | parameters, references, regeneration, the mapping of `DraftError` |

The same `Surface::drafted` builds the sides of a drafted extrusion over ellipses and splines, which `drafted.rs` refuses today ([extrude-start-draft.md](../extrude-start-draft.md), open points); that is a stage of the extrude, not of this feature.

**Tolerances.**

| Decision | Kind | Function and tolerance | `Within` |
|---|---|---|---|
| a Plane is parallel to P | direction, lever the diagonal of the box of the Face | `n.is_parallel_within(d, size, LINEAR_RESOLUTION)` | – (yes or no): parallel gives `NoNeutralCurve` |
| an axis or an extrusion direction lies along d | direction, the same lever | `axis.is_parallel_within(d, size, LINEAR_RESOLUTION)` | – |
| the angle lies in (0, π/2) | a parameter as given | `compare_exact` with the reason "an angle as given against the ends of its range" | – |
| the drafted Surface folds within the box of the Face | length from the fold along the ruling: 1 / (κ · sin α) − v | `classify(·, LINEAR_RESOLUTION)` | fails with `SurfaceEnds`: a regular Surface is not proven |
| a Face is already at α | none: no special case; its drafted Surface equals the old one within the resolution, and the rule decides its Edges as images | – | – |
| images and normals of Edges | the shared rule | [local-face-operations.md](local-face-operations.md#tolerances) | – |

## Contracts

| Error | Data | When |
|---|---|---|
| `Reference` | the index | the neutral plane or a Face does not resolve |
| `Parameter.NotPlanarFace` | the Face | the neutral Face is not planar |
| `Parameter.DraftAngleOutOfRange` | the angle | the angle is not in (0, π/2) |
| `Parameter.NotSolid` | the Body | a Face of a sheet |
| `Parameter.NoNeutralCurve` (new) | the Face | the Face is parallel to the neutral plane |
| `Parameter.NotDraftable` (new) | the Face | its Surface is not ruled in the planes perpendicular to its neutral curve |
| `Operation.Offset.*` | the objects of the skin | the local operation fails ([local-face-operations.md](local-face-operations.md#contracts)) |
| `Operation.Boolean.*` | – | the Boolean of a decomposition fails |

The two new codes carry the name of the Face, so that the UI marks it.

## Costs

Those of the local operation ([local-face-operations.md](local-face-operations.md#costs)), plus per drafted Face its neutral curve and drafted Surface, O(1): a `Drafted` Surface holds its Curve and fits nothing. An evaluation of a `Drafted` Surface costs one evaluation of its curve with three derivatives and a few vector operations; it allocates nothing. The smooth closure costs O(Lanes of the Faces reached).

## UI

- **Module** `app/packages/ui/src/features/draft-feature.tsx`, `DRAFT_FEATURE`, registered in `features/registry.ts`; group `modify`, on the features tab.
- **Page** (section `draft.section`): the neutral plane (`planeChoiceField`: base plane, planar Face or construction plane, hint `draft.neutralHint`); the Faces to draft (`SelectionBox`, kind `face`, only Faces of solids, hint `draft.facesHint`); the draft angle (`MeasureField`, unit angle, `draft.angle`, marked invalid on `Parameter.DraftAngleOutOfRange`); the reversal of the pull (`DirectionToggle`, `draft.reversePull`); along tangent (`CheckField`, `draft.propagate`).
- **Preview:** the ghost preview with its modes, as Hollow (`ghostPreview`). An arrow of the pull on the neutral plane is a later addition, drawn from a direction the kernel reports, because the UI computes no geometry.
- **Complete** when a neutral plane and at least one Face are chosen.
- **Collision.** The draft analysis uses the command id `draft` and the keys `tip.draft` and `draft.*`. They are renamed to `draftAnalysis` (`command.draftAnalysis`, `tip.draftAnalysis`, `draftAnalysis.*`), so that the feature gets `draft` as Hollow has `hollow`.

**i18n keys** (en; de in brackets):

| Key | en | de |
|---|---|---|
| `tip.draft` | Tilt faces of a solid to a draft angle against a pull direction, about where they cross a neutral plane. | Flächen eines Volumenkörpers um ihren Schnitt mit einer neutralen Ebene auf eine Formschräge gegen die Ausformrichtung neigen. |
| `draft.section` | Draft | Formschräge |
| `draft.neutral` | Neutral plane | Neutrale Ebene |
| `draft.neutralHint` | Pick a planar face or a plane. The faces keep their size where they cross it. | Ebene Fläche oder Ebene wählen. Dort behalten die Flächen ihre Größe. |
| `draft.faces` | Faces to draft | Zu neigende Flächen |
| `draft.facesHint` | Pick faces of solids. | Flächen von Volumenkörpern wählen. |
| `draft.angle` | Draft angle | Formschräge |
| `draft.reversePull` | Reverse pull direction | Ausformrichtung umkehren |
| `draft.propagate` | Along tangent | Tangentialen Flächen folgen |
| `error.Parameter.NoNeutralCurve` | {o0} is parallel to the neutral plane: there is nothing to tilt it about. | {o0} liegt parallel zur neutralen Ebene: Es gibt nichts, um das sie sich neigen ließe. |
| `error.Parameter.NotDraftable` | {o0} cannot be drafted: only planes, cylinders, cones and extruded faces along the pull direction can be. | {o0} lässt sich nicht neigen: Das geht nur bei Ebenen, Zylindern, Kegeln und ausgetragenen Flächen entlang der Ausformrichtung. |

`token.Draft` exists (Draft, Formschräge).

## Translation of old files

The translator of old part files (today `pm-testing`, module `fwpart`) gets `"draft" => self.draft(f)`. Every field:

| Old field | In the earlier application | Translated |
|---|---|---|
| `id`, `name`, `num`, `suppressed`, the document's `rollback` | key, display name, number, suppression, rollback | as for every feature: a suppressed one is left out, the features of the kernel made from it are kept under the `id`, the kernel names them by their token |
| `neutral` `{kind: "std" \| "feature" \| "face", id}` | the neutral plane | `Builder::plane_choice`, which gives the `PlaneChoice` and whether its normal runs against the old one (`turned`, only the old top plane) |
| `faces` | names of Faces | `Builder::faces` per name, by the points of the block `located` |
| `angle` | degrees, relative to each Face, default 0 | radians, made absolute per Face (below); an expression is not translated |
| `flip` | reverses the pull | `flip` = old `flip` XOR `turned` |
| `propagate` | the closure by the normals at the middle of each Edge | `propagate` |

**The pull.** The old pull was the old plane normal, negated for a Face and with `flip`. The new rule is the same with the new normal, which differs only for the old top plane; hence the XOR with `turned`.

**The angle.** Per Face let β be the angle by which its outward normal n leans towards the old pull p, β = atan2(n · p, \|n × p\|), from its normal in the block `located` (or in the state before the feature). The old result is the Face at β + α_old; the new feature needs it as its absolute angle. Where \|β\| times the diagonal of the Face is within the linear resolution for every Face (all Cylinders, Cones and extrusions, which the old code required to be along the pull, and every side of an extrusion), one Draft with α = α_old. Otherwise the translator takes the smooth closure itself, groups the Faces by β + α_old (two angles are one where they agree within the linear resolution over the diagonal of the Face), and writes one Draft per group without `propagate`, in the order of first appearance; a group with a negative angle gets the pull reversed and the angle negated; a group at 0 or at π/2 within that tolerance is not translated (`TranslationError::Unsupported`). The drafted Surfaces are independent of each other, so the drafts in sequence give the Edges between the groups as one draft would.

**Old errors.** A feature the old regeneration failed is suppressed by the translator when features follow it, so new behaviour there changes no old shape. For comparison:

| Old code | New |
|---|---|
| `NoFaces` | precondition of the constructor; the translator writes no feature |
| `MissingReference` | `Reference` |
| `InvalidValue` (angle) | `Parameter.DraftAngleOutOfRange` |
| `FaceNotPlanar` | `Parameter.NotPlanarFace` |
| `DraftParallelFace` | `Parameter.NoNeutralCurve` |
| `DraftAxisNotParallel`, `DraftUnsupported` | `Parameter.NotDraftable` (a Cone along d is now drafted) |
| `DraftTangentFaces` | none: the rule decides the Edge (open point 3) |
| `DraftTooLarge`, `DraftFailed` | `Operation.Offset.*` |

## Tests

**Unit tests** (`pm-geometry`): `DraftedSurface` against finite differences of its evaluation for its derivatives; a line and a circle through `Surface::drafted` against the general `Drafted` Surface at sample points (the special cases against the general case); the fold of a circle at v = r / sin α; developability (the normal constant along a ruling). `Surface::drafted` for every row of the table of Faces and both senses of d: the image of the old point at (u, v) is T((u, v) + s), and a point on N is its own image.

**Operation tests** (`pm-operations`, module `draft`), volumes by hand:

| Case | Expected |
|---|---|
| block 40 × 40 × 20 on the bottom, sides drafted 5°, neutral the bottom, pull up | frustum, top edge 40 − 40 tan 5° = 36.50045, volume 29282.008 |
| the same, pull down | widening, top edge 43.49955, volume 34881.283 |
| block 40 × 40 × 20 with a through hole Ø10, the hole drafted 5°, pull up | the hole widens to Ø13.49955 at the top, volume 29815.372 |
| boss Cylinder r 10, height 20, drafted 3°, neutral its foot | Cone frustum, top radius 8.95184, volume 5647.619 |
| the block, neutral plane at mid height | the bottom edge 41.74977, the top 38.25023; volume 32000 + (8000 / 3) tan² 5° = 32020.411 |
| block with a vertical round, side and round drafted with `propagate` | turned Plane tangent to a Cone, one Body, the round still smooth |
| a Face parallel to the neutral plane | `NoNeutralCurve` with the Face |
| a sphere Face | `NotDraftable` with the Face |
| a block 10 × 10 × 20, its sides drafted 20°, neutral the bottom | the walls meet at 5 / tan 20° = 13.73739 below the top, which vanishes: a pyramid of four triangular walls, volume 457.913 |

**Part tests** (`kernel/parts/draft`): the cases above as parts, and the translated fixtures of the earlier application (`earlier-<fixture>`), each with the earlier volume in its description: `draft-consumes-neighbour-seq-30` (2834.952603), `-228` (29486.668231), `-230` (26310.497262), `-336` (27547.132023), `-484` (22749.230161), `-54` and `-206` (with their later features failing in the earlier application, as recorded), `grip-half-drafted-along-x` (18875.68), `rib-across-dome-key-opening` (168536.283), `shell-cbore-past-drafted-wall` (10761.61), `shell-lofted-handle-widened-133134` (57831.09), and the tutorial parts `tut-draftCyl`, `tut-draftRounded`, `tut-draftSpline` (needs the `Drafted` Surface), `tut-housing`.

**Comparison checks** (for the user to run; none run here):

| # | Part and feature | Measure | Decides |
|---|---|---|---|
| S1 | block 40 × 40 × 20 whose one side leans 10° inward towards the top; Draft of that side 5°, neutral the bottom face | the angle of the side to the pull: 5° (absolute) or 15° (relative); and with the side leaning 10° outward | absolute or relative angle |
| S2 | block 40 × 40 × 20; Draft of the four sides 5°, neutral the bottom face, no reverse | the top face: 1332.283 (narrows away from the face, into the material) or 1892.211 (along its outward normal) | the default pull from a Face |
| S3 | block 40 × 40 × 20 with one vertical Edge rounded R5; Draft 3° of one side next to the round only, without propagation | builds (which shape), or the error | a drafted Face beside an undrafted tangent one |
| S4 | block with a through hole Ø10; Draft 5° of the hole, neutral the bottom | the top diameter: 13.49955 expected | the side of the material at holes |
| S5 | a wall extruded from a spline, drafted 3° | volume against ours | the `Drafted` Surface |
| S6 | a Face of a sphere, a torus and a free-form Face | builds or refuses; if it builds, what Surface | `NotDraftable` |
| S7 | the block of S2 with a draft, mirrored with the draft as a seed | which way the mirrored instance narrows | the row in [pattern.md](../pattern.md), section 17 |

## Open points

1. **Absolute or relative angle.** Recommendation: absolute, because it is what a draft angle means for the mould (the angle a draft analysis checks) and it is defined from the neutral curve alone.
2. **The pull from a Face.**
3. **A drafted Face beside an undrafted tangent one.** The earlier application refused it (`DraftTangentFaces`). By the rule the Edge is sharp with a tangent end on the neutral plane; above it, a drafted boss Face moves away from a tangent Plane, the two no longer meet, and the skin fails there with the Edge. Recommendation: keep the rule and the clean failure; the page offers "Along tangent", which is what the user means in nearly every such case.
4. **Faces that are not ruled.**
5. **Neighbours that run out partly** (the old seq-110, seq-42, seq-269): depend on the skin ([local-face-operations.md](local-face-operations.md#open-points), item 1).
6. **Mirror and pattern.** Recommendation: under a reflection the instance reverses `flip` where the neutral is a plane (the mirrored plane gets the right-handed frame of the rule there, whose normal is the reflected one reversed) and nothing where it is a Face, whose side of the material the reflection takes along; added to the table of [pattern.md](../pattern.md), section 17, once S7 confirms it.
7. Recommendation: separate features when a part needs them.
