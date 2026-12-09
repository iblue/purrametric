# Dome

Status: draft, not signed off.

This document specifies the feature Dome (in German "Kuppel", in the earlier application `dome`): a circular planar Face of a solid replaced by a sphere cap or a half spheroid of a height, rising out of the material or sunk into it as a recess. It is a local face operation; the rule it shares with Draft and Move Face is in [local-face-operations.md](local-face-operations.md).

## Goal

A circular planar Face becomes a dome of the height given: a cap of a sphere through its rim, or half of an ellipsoid of revolution (elliptical), on the side the Face faces, or as a recess into the material. Every part of the earlier application with a `dome` opens with the shape it had there.

## Principle

**Rule: the dome replaces a Face F by the dome Surface D, which has the boundary of F as its boundary and rises by the height h along the normal of F, out of the material, or into it with `reverse`. The result is B ∪ T, or B − T for a recess, with T the solid between F and D.**

The map of F is the identity on its boundary and moves its interior onto D; every other Face keeps its Surface. By additivity of the winding number the regularized image of the boundary is exactly that Boolean, whatever T meets ([local-face-operations.md](local-face-operations.md#regularization)): a dome wider than the opening of a pocket joins the wall of the pocket, a recess that reaches the far side of a plate opens it.

**The dome Surface** over a disc F of radius a, centre c and unit normal n on the side of the dome:

| Option | D | Its geometry |
|---|---|---|
| spherical | the cap of the Sphere through the rim of F with height h | radius r = (a² + h²) / (2h), centre c + (h − r) · n; less than a hemisphere for h < a, a hemisphere for h = a, more than a hemisphere and wider than F for h > a |
| elliptical | half of the spheroid with semi-axes a, a (in the plane of F) and h (along n) | centre c; it meets the plane of F at a right angle, so that it continues the wall of a cylindrical boss tangentially |
| either, h = a | the hemisphere | the elliptical case is the spherical one: the spheroid with equal semi-axes is a Sphere (special case, tested against the general spheroid) |

### Two computations of the one rule

**What the construction knows is built, and only the rest is asked** (the bottom-up construction, Principle; the decision "direct construction where it is proven, otherwise the difference" of [hollow.md](../hollow.md#decisions)). The construction knows that the rim of D is the rim of F and that the disc of T is F. So:

1. **Where D meets no Face of B but the neighbours of F along the rim, the result is B with F on the Surface D.** F keeps its Loop and its Edges; nothing is intersected and nothing is found again by tolerance. This is the raw image R, embedded.
2. **Otherwise the result is the Boolean of B and T**, the general case, which gives the same solid in case 1 and is the test of it.

The condition of case 1 is proven from the geometry, per Face of B, before anything is changed, as the nested difference of Hollow proves its conditions; it is not assumed from the height.

### Which Faces get a dome

| Face | Result |
|---|---|
| planar, one Loop, all its Edges on one circle (one ring Edge, or arcs of one circle that run once around) | the dome |
| not planar | `Parameter.DomeUnsupported` |
| more than one Loop (a disc with a hole) | `Parameter.DomeUnsupported` |
| a Loop with an Edge off the circle (an ellipse, a polygon, a slot, a segment of a disc) | `Parameter.DomeUnsupported` |

This is the domain of the earlier application.

### Cases

| Situation | Result | Computation |
|---|---|---|
| the top of a cylindrical boss, spherical, h < a | the cap within the cylinder over F; the rim Edge stays, sharp | 1 |
| the same, h = a, or elliptical | the hemisphere or the half spheroid, tangent to the side of the boss: the rim Edge becomes smooth | 1 |
| the same, spherical, h > a | the cap wider than the boss, overhanging its rim | 1: the Sphere meets the Cylinder of the side again only above F, where the side has no Face |
| a dome on the floor of a blind hole, spherical, h < a | the cap rises from the floor within the hole | 1 |
| the same, h = a, or elliptical | the dome touches the wall of the hole along the rim from inside; wall and dome meet there at the angle 0 | 1 (D meets the wall in the rim only); check D5 |
| the same, spherical, h > a | the cap is wider than the hole and runs into its wall: the union joins them, the wall is cut along the new Edge | 2 |
| a recess, h ≤ a or elliptical | a cavity under F, open through the rim | 1 |
| a recess, spherical, h > a | a cavity wider than its opening (the earlier application refused it) | 1, or 2 where the cavity reaches a wall |
| a recess deeper than the material under F | the cavity opens on the far side | 2 |
| a recess that leaves several pieces | several Bodies with the name of the Body, which the namer distinguishes | 2 |

## Feature definition

**Parameters.**

| Parameter | Type | Meaning | Valid |
|---|---|---|---|
| `face` | `Reference` | the Face to dome | resolves (`Need::One`) to a Face of a solid in the domain above |
| `height` | `f64`, mm | the height of the dome | finite, above 0 |
| `elliptical` | `bool` | half spheroid instead of a sphere cap | – |
| `reverse` | `bool` | a recess into the material | – |

A new feature on the page: the selected Face if it is one, `height` = `DEFAULT_DOME_HEIGHT` (5 mm, the default of the earlier application), `elliptical` and `reverse` off.

**Header and token.** `DomeFeature` in `pm-features`, module `dome`, with a `FeatureHeader` (name `Dome n`) and `Feature::Dome`. The token `Dome` is new: the next free value of `Token` when it is built (97 today; other features designed beside this one take new tokens too), with `TOKEN_SLOTS`, `Token::ALL` and the display name updated.

**Regeneration.** Resolve the Face; check the domain; build T; prove case 1 and change F, or unite or subtract; the Body keeps its name.

**Names.** The dome Face takes the name of F: it is F on a new Surface, as a drafted or moved Face keeps its name. In case 2 the dome Face of T is given the name of F before the Boolean; the disc of T lies on F and cancels with it, is named `Side(F)` and never survives. The rim Edges stay between the same Faces and keep their names; new Edges (where T meets other Faces) and Vertices are named by the namer. If the result falls apart (a recess that cuts a thin part in two), the namer distinguishes the pieces.

**Suppression and rollback.** Suppressed or rolled back, the feature does nothing; since the dome Face has the name of F, references to F and to its rim resolve with and without it.

**As a seed of a pattern or a mirror** ([pattern.md](../pattern.md), sections 8 and 17): its Face follows rules 2 and 3 there; a reflection reverses nothing, because the side of the dome is that of the material of the Face.

**Protocol and file.** `FeatureSpec::Dome { face, height, elliptical, reverse }` in `pm-protocol`; `FeatureFile::Dome { name, suppressed, face, height, elliptical, reverse }` in `pm-api`, the two flags written only when true.

## Algorithm

1. **The Face.** Resolve it; a Face of a sheet fails with `NotSolid`. Check that it is planar, has one Loop, and that every Edge of the Loop is an arc of one circle; take a, c and n (the normal the Face faces, negated with `reverse`).
2. **The profile.** In a plane through the axis (c, n), towards the start of the first Edge of the Loop, so that the parameters of D do not depend on anything arbitrary: the meridian from the rim point (a, 0) to the apex (0, h) (an arc of the circle of radius r about (0, h − r), or a quarter of the ellipse with semi-axes a and h about the origin), the segment of the axis from the apex to c, and the radius from c to the rim, as a planar sheet (`OperationsWorld::planar_sheet`).
3. **The tool.** `OperationsWorld::revolve` of the sheet by a full turn about the axis: the segment on the axis gives no Face, the meridian the dome Face K with a pole at the apex, the radius the disc; T is a solid of two Faces and one ring Edge. A closed Face has no seam Edge in this kernel, so the rim of T is one ring whatever the Edges of F are.
4. **The proof of case 1.** For every Face G of B other than F: G shares no Edge with F and its box tree parts from that of K (`EnclosedFace::is_apart_from`), or the intersection of K and G (`FaceAlgorithmsFaceRef::intersect`) is empty; for a neighbour G of F the intersection holds nothing but the Edges G shares with F, which are given to it as known branches (`Hints::known`), so that a dome tangent to G along the rim is not searched as a touch.
5. **Case 1.** F is rebuilt on the Surface of K, with the facing of K, turned for a recess, under its name and with its Edges (`World::strip_face`, `World::add_face`, as the offset of a solid rebuilds a Face without the Loops of its feet); every Lane of its Loop takes the curve of its Edge in the parameter plane of D, a line along the parallel of D through the rim with the parameter of the circle of the Edge. A rim Edge whose two Faces now meet smoothly (`OrientedLaneRef::meets_smoothly`) is marked smooth (`EdgeMut::set_smooth`). T is removed.
6. **Case 2.** K takes the name of F; `OperationsWorld::boolean` of the Body with T, `Unite` or `Subtract` for `reverse`; the Faces the Boolean leaves side by side on one Surface are merged (`merge_faces_along`).

**Reused.** `planar_sheet`, `revolve`, `boolean`, `merge_faces_along`; `EnclosedFace`, `FaceAlgorithmsFaceRef::intersect`; nothing of the skin.

**New or changed.**

| What | Crate | Why |
|---|---|---|
| the sweep Surface about a circle takes a profile that ends on the axis of the circle: a pole there, as the Sphere, the Cone and the NURBS Surface of revolution have one (`Singularity`) | `pm-geometry`, `SweepSurface`; `pm-operations`, module `sweep` | the elliptical dome. A curve with no analytic Surface of revolution is carried on the sweep Surface about the circle of its turn today, and refused where it touches the axis (`SweepError::Unsupported`), because the Surface is not regular there. With the pole the half spheroid is that Surface, and so is every curve revolved up to the axis: a Revolve of a half ellipse or of a rational curve gains it too |
| a revolved quarter of an ellipse with equal semi-axes is a circle and sweeps a Sphere | `pm-geometric-algorithms`, `revolve` | the special case h = a, in the one place that chooses the analytic Surface of a revolved curve |
| `OperationsWorld::dome_face(face, height, elliptical, reverse, name)` with `DomeError { NotACircularFace(FaceId), Sweep(SweepError), Boolean(BooleanError) }` | `pm-operations`, new module `dome` | the tool, the proof and the two computations; an operation of its own because the proof and the change of F need the World |
| `DomeFeature`, `ParameterError::DomeUnsupported { face }`, `OperationKind::Dome` | `pm-features` | the feature |
| `Token::Dome` | `pm-naming` | the name of the feature |

**Rejected: a Surface `Spheroid`.** An ellipsoid of revolution as a new analytic Surface would be a second Surface of revolution of a curve beside the one the kernel has, for one curve: a special case without its general case. It would bring no closed form the kernel could use (the closed forms of the intersections are those of the Plane, the Cylinder, the Cone, the Sphere and the Torus with each other), and every algorithm over the kinds of Surface would get a new arm. **Rejected: the ellipse fitted as a NURBS curve and revolved as one.** It builds today, but it approximates twice (the ellipse, then the turn) what the sweep about a circle holds exactly, and the tangency to the wall of a boss would hold only within the fit.

**Tolerances.**

| Decision | Kind | Function and tolerance | `Within` |
|---|---|---|---|
| the Edges of the Loop lie on one circle | lengths and directions of two Curves of the model: centres, radii, axes | `c1.coincides(c2, tol)`, `compare_with_tolerance(r1, r2, tol)`, `z1.is_parallel_within(z2, r, tol)`, tol the sum of the tolerances of the two Edges | one circle: two circles within their tolerances are the same circle |
| the height is above 0 | a parameter as given | `compare_exact` with the reason "a length as given against 0" | – |
| the spheroid is a Sphere | length: the difference of the semi-axes | `compare_with_tolerance(h, a, LINEAR_RESOLUTION)` | a Sphere (the special case gives the same Surface within the resolution) |
| K meets a Face of B | the proof of the nested difference: box trees, then the intersection with the tolerances of the two Faces | `EnclosedFace::is_apart_from`, `FaceAlgorithmsFaceRef::intersect` | what is not proven apart is case 2 |
| a rim Edge is smooth | directions, lever the diameter of the rim | `OrientedLaneRef::meets_smoothly` | – (yes or no) |

## Contracts

| Error | Data | When |
|---|---|---|
| `Reference` | the index | the Face does not resolve, or resolves to more than one Face |
| `Parameter.LengthNotPositive` | the height | not above 0 or not finite |
| `Parameter.NotSolid` | the Body | a Face of a sheet |
| `Parameter.DomeUnsupported` (new) | the Face | the Face is not planar, has more than one Loop, or its Loop leaves the circle |
| `Operation.Sweep.Unsupported` (of `OperationKind::Dome`) | – | an elliptical dome with h ≠ a, until the sweep Surface has its pole (open point 2); any other failure of the profile or the revolution of a valid disc is a bug (`Bug::raise`) |
| `Operation.Boolean.*` | the objects | the Boolean of case 2 fails |

The World is unchanged by an error.

## Costs

A profile of three Edges and its revolution, O(1). The proof: the box tree of K against that of every Face of B, O(Faces) tests, and an intersection only where they do not part, which for a dome within its opening are the neighbours of F. Case 1 replaces one Face and its Lanes and keeps every other object with its ID. Case 2 costs the Boolean of the Body with a tool of two Faces. No allocation beyond those of the operations.

## UI

- **Module** `app/packages/ui/src/features/dome-feature.tsx`, `DOME_FEATURE`, registered in `features/registry.ts`; group `modify`, on the features tab.
- **Page** (section `dome.section`): the Face (a selection of one Face of a solid, hint `dome.faceHint`); the height (`MeasureField`, unit length, `dome.height`, marked invalid on `Parameter.LengthNotPositive`); elliptical (`CheckField`, `dome.elliptical`); recess (`DirectionToggle`, `dome.reverse`).
- **Preview:** the ghost preview with its modes (`ghostPreview`).
- **Complete** when a Face is chosen.

**i18n keys** (the English texts; the German dictionary gets its entries when the feature is built):

| Key | Text |
|---|---|
| `tip.dome` | Raise a dome on a circular planar face of a solid, a sphere cap or half an ellipsoid, or sink it in as a recess. |
| `token.Dome` | Dome |
| `dome.section` | Dome |
| `dome.face` | Face |
| `dome.faceHint` | Pick a circular planar face of a solid. |
| `dome.height` | Height |
| `dome.elliptical` | Elliptical |
| `dome.reverse` | Recess |
| `error.Parameter.DomeUnsupported` | A dome stands on a planar face bounded by one circle; {o0} is not one. |

## Translation of old files

The translator of old part files (today `pm-testing`, module `fwpart`) gets `"dome" => self.dome(f)`. Every field:

| Old field | In the earlier application | Translated |
|---|---|---|
| `id`, `name`, `num`, `suppressed`, the document's `rollback` | key, display name, number, suppression, rollback | as for every feature |
| `face` | the name of one Face, or null | `Builder::faces` for the name; exactly one Face, otherwise `TranslationError::Query`; null failed there (`MissingReference`) and writes no feature |
| `height` | mm, default 0 | `height`; an expression is refused, as the translator refuses every expression until [variables.md](variables.md) is built |
| `elliptical` | half ellipsoid | `elliptical` |
| `reverse` | recess | `reverse` |

The earlier application built the same tool (a revolved profile of the same meridian) and always the Boolean, so the shapes agree. Its normal was that of the Face at its centre, the one the Face faces, as here.

**Old errors.** A feature the old regeneration failed is suppressed by the translator when features follow it. For comparison:

| Old code | New |
|---|---|
| `MissingReference` | `Reference` |
| `InvalidValue` (height not above 0) | `Parameter.LengthNotPositive` |
| `InvalidValue` (recess, spherical, h > a) | built |
| `DomeUnsupported` | `Parameter.DomeUnsupported` |

## Tests

**Unit tests**: the sweep Surface about a circle with a pole (`pm-geometry`) against finite differences of its evaluation, at and beside the pole, and for a quarter circle against the `Sphere` at sample points; revolve of a quarter ellipse about its axis gives that sweep Surface and of a quarter circle a `Sphere` (`pm-operations`).

**Operation tests** (`pm-operations`, module `dome`) and **feature tests** (`pm-features`), volumes by hand:

| Case | Expected |
|---|---|
| cylinder r 10, height 20; dome h 5 on its top | 6283.185 + π · 5 · (300 + 25) / 6 = 7134.033; case 1, the side and the bottom of the cylinder unchanged (same IDs) |
| the same, elliptical | 6283.185 + (2/3) π · 100 · 5 = 7330.383; the rim Edge smooth |
| the same, h 10, spherical and elliptical | both 8377.580, both on a Sphere, the rim Edge smooth |
| the same, h 15, spherical | the cap overhangs the rim: 6283.185 + π · 15 · (300 + 225) / 6 = 10406.525 |
| the same, h 5, recess | 5432.337; elliptical 5235.988 |
| every case above forced through case 2 | the same Body as by case 1: the same Faces, Edges and volume (the special case against the general case) |
| block 60 × 60 × 40 with a blind hole Ø20, depth 10, in its middle; recess h 15, spherical, in the floor of the hole | 144000 − 1000π − π · 15 · (300 + 225) / 6 = 136735.067 |
| the same block; dome h 5 on the floor of the hole | 141709.255 |
| the same block; dome h 15, spherical, on the floor | case 2: the cap runs into the wall of the hole; one solid, valid, its volume against the Boolean of the block with the hole and a ball built by hand |
| plate 60 × 60 × 4 with a boss r 10 of height 2; recess h 8, spherical, in the top of the boss | case 2: the cavity opens on the far side of the plate; one solid with a hole |
| a planar Face bounded by a square | `DomeUnsupported` with the Face |
| a disc with a hole | `DomeUnsupported` |
| the dome Face keeps the name of the Face it replaced; a fillet on the rim after the dome resolves with the dome suppressed and not | – |

**Part tests** (`kernel/parts/dome`): the cases above as parts. No part file of the earlier application has a dome (none among its fixtures, its tutorial parts and the parts of its users); parts of its users with domes, translated, are added when they come.

**Comparison checks** (for the user to run; none run here):

| # | Part and feature | Measure | Decides |
|---|---|---|---|
| D1 | cylinder r 10, height 20; Dome 5 on the top | volume 7134.033 | the sphere cap |
| D2 | the same, elliptical dome | volume 7330.383 | the half spheroid of height h |
| D3 | block 60 × 60 × 40 with a blind hole Ø20 depth 10; Dome 15, reverse, on the floor | builds (136735.067) or refuses | a recess wider than its opening |
| D4 | Dome on an elliptical Face, on a square Face (with and without "continuous dome") and on the cylindrical side of a boss | what it builds | the next stage of the domain |
| D5 | the block of D3; Dome 15 on the floor, not reversed; and an elliptical Dome 5 on the floor | the shape where the cap meets the wall of the hole; whether the dome that touches the wall builds | the union with the wall, the dome tangent to a wall from inside |
| D6 | the cylinder of D1; Dome 15 on the top, not elliptical | volume 10406.525 (a sphere cap wider than the boss) or another shape | the spherical dome higher than its radius |

## Open points

1. Recommendation: none of them in this stage; `DomeUnsupported` names the Face.
2. **The pole of the sweep Surface** is a change of the geometry beside this feature; until it is built, an elliptical dome with h ≠ a fails with `Operation.Sweep.Unsupported`. Question: build the pole with this feature, or the Dome first without the elliptical option? Recommendation: with this feature, as a step of its own before it; the old parts need neither (none has a dome), and a Revolve of a half ellipse, which fails today, is the more frequent use of it.
3. **The spherical dome higher than its radius** (D6): by the rule a cap wider than F, as the earlier application built it. Recommendation: keep it unless D6 shows another Surface, which would then be a third option, not a change of this one.
4. **Several Faces** in one Dome: each has a tool of its own, and the cases are decided per Face. Recommendation: `face` stays one reference in this stage; a list later changes only the file (`faces`, with `face` still read).

## Links to add

- [surface-features.md](../surface-features.md), "Revolve and Sweep: the profile at the axis": a curve without an analytic Surface of revolution that ends on the axis (the pole of the sweep Surface).
- [sweep.md](../sweep.md): the pole of a sweep Surface about a circle.
- [pattern.md](../pattern.md) and `README.md`: by [local-face-operations.md](local-face-operations.md#links-to-add).
