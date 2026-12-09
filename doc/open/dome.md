# Dome

Status: draft, not signed off.

This document specifies the feature Dome (in German "Kuppel", in the earlier application `dome`): a circular planar Face of a solid replaced by a sphere cap or a half spheroid of a height, rising out of the material or sunk into it as a recess. It is a local face operation; the rule it shares with Draft and Move Face and why the Dome is computed as a Boolean are in [local-face-operations.md](local-face-operations.md).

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

### Which Faces get a dome

| Face | Result |
|---|---|
| planar, one Loop, all its Edges on one circle (one closed circle, or arcs of one circle) | the dome |
| not planar | `Parameter.DomeUnsupported` |
| more than one Loop (a disc with a hole) | `Parameter.DomeUnsupported` |
| a Loop with an Edge off the circle (an ellipse, a polygon, a slot) | `Parameter.DomeUnsupported` |

This is the domain of the earlier application.

### Cases

| Situation | Result |
|---|---|
| the top of a cylindrical boss, h ≤ a | the cap lies within the cylinder over F; the rim Edge stays, F's neighbour unchanged |
| the same, elliptical | the half spheroid, tangent to the side of the boss |
| a spherical dome with h > a on the floor of a blind hole | the cap is wider than the hole and runs into its wall: the union joins them, the wall is cut along the new Edge |
| a recess, h ≤ a or elliptical | a cavity under F, open through the rim |
| a recess, spherical, h > a | a cavity wider than its opening (the earlier application refused it, open point 3) |
| a recess deeper than the material under F | the cavity opens on the far side |

## Feature definition

**Parameters.**

| Parameter | Type | Meaning | Valid |
|---|---|---|---|
| `face` | `Reference` | the Face to dome | resolves (`Need::One`) to a Face of a solid in the domain above |
| `height` | `f64`, mm | the height of the dome | finite, above 0 |
| `elliptical` | `bool` | half spheroid instead of a sphere cap | – |
| `reverse` | `bool` | a recess into the material | – |

A new feature on the page: the selected Face if it is one, `height` = `DEFAULT_DOME_HEIGHT` (5 mm, the default of the earlier application), `elliptical` and `reverse` off.

**Header and token.** `DomeFeature` in `pm-features`, module `dome`, with a `FeatureHeader` (name `Dome n`) and `Feature::Dome`. The token `Dome` is new: the next free value of `Token` (97 today), with `TOKEN_SLOTS`, `Token::ALL` and the display name updated; the value is taken when it is built, since other work may take 97 first.

**Regeneration.** Resolve the Face; check the domain; build T; unite or subtract; the result replaces the Body under its name.

**Names.** The dome Face takes the name of F: it is F on a new Surface, as a drafted or moved Face keeps its name. The disc of T lies on F and cancels with it; it is named `Side(F)` and never survives. The rim Edge stays between the same two Faces and keeps its name; new Edges (where T meets other Faces) and Vertices are named by the namer. The Body keeps its name; if the result falls apart (a recess that cuts a thin part in two), the namer distinguishes the pieces.

**Suppression and rollback.** Suppressed or rolled back, the feature does nothing; since the dome Face has the name of F, references to F and to its rim resolve with and without it.

**Protocol and file.** `FeatureSpec::Dome { face, height, elliptical, reverse }` in `pm-protocol`; `FeatureFile::Dome { name, suppressed, face, height, elliptical, reverse }` in `pm-api`, the two flags written only when true.

## Algorithm

1. **The Face.** Resolve it; a Face of a sheet fails with `NotSolid`. Check that it is planar, has one Loop, and that every Edge of the Loop is an arc of one circle; take a, c and n (the normal the Face faces, negated with `reverse`).
2. **The profile.** In the plane through the axis (c, n) and the first Vertex of the Loop, so that the seam of the dome ends at that Vertex and the rim stays one Edge: the meridian from the rim point (a, 0) to the apex (0, h) (an arc of the circle of radius r about (0, h − r), or a quarter of the ellipse with semi-axes a and h about the origin), the segment of the axis from the apex to c, and the radius from c to the rim, as a planar sheet (`OperationsWorld::planar_sheet`).
3. **The tool.** `OperationsWorld::revolve` of the sheet by a full turn about the axis: the segment on the axis gives no side Face, the meridian the dome Face, the radius the disc; T is a solid of two Faces.
4. **The result.** `OperationsWorld::boolean` of the Body with T, `Unite` or `Subtract` for `reverse`; the tool is removed.

**Reused.** `planar_sheet`, `revolve`, `boolean`; nothing of the skin.

**New or changed.**

| What | Crate | Why |
|---|---|---|
| `Surface::Spheroid(Spheroid)`: an ellipsoid of revolution with a frame, its equatorial radius and its polar semi-axis, its poles handled as those of the Sphere | `pm-geometry` | the elliptical dome; revolve refuses an ellipse that reaches the axis today (`SweepError::Unsupported`), because the sweep Surface would not be regular at the pole |
| revolve: an arc of an ellipse whose centre lies on the axis and one of whose axes is the axis gives a `Spheroid`; with equal semi-axes a `Sphere` | `pm-operations`, module `sweep` | the one place that chooses the analytic Surface of a revolved Curve; Revolve features with such ellipses gain it too |
| `DomeFeature`, `ParameterError::DomeUnsupported { face }` | `pm-features` | the feature |
| `Token::Dome` | `pm-naming` | the name of the feature |

**Tolerances.**

| Decision | Kind | Function and tolerance | `Within` |
|---|---|---|---|
| the Edges of the Loop lie on one circle | lengths and directions of two Curves of the model: centres, radii, axes | `c1.coincides(c2, tol)`, `compare_with_tolerance(r1, r2, tol)`, `z1.is_parallel_within(z2, r, tol)`, tol the sum of the tolerances of the two Edges | one circle: two circles within their tolerances are the same circle |
| the height is above 0 | a parameter as given | `compare_exact` with the reason "a length as given against 0" | – |
| the spheroid is a Sphere | length: the difference of the semi-axes | `compare_with_tolerance(h, a, LINEAR_RESOLUTION)` | a Sphere (the special case gives the same Surface within the resolution) |

## Contracts

| Error | Data | When |
|---|---|---|
| `Reference` | the index | the Face does not resolve, or resolves to more than one Face |
| `Parameter.LengthNotPositive` | the height | not above 0 or not finite |
| `Parameter.NotSolid` | the Body | a Face of a sheet |
| `Parameter.DomeUnsupported` (new) | the Face | the Face is not planar, has more than one Loop, or its Loop leaves the circle |
| `Operation.Sweep.Unsupported` (of `OperationKind::Revolve`) | – | an elliptical dome with h ≠ a, until the spheroid exists (open point 1); any other failure of the profile or the revolution of a valid disc is a bug (`Bug::raise`) |
| `Operation.Boolean.*` | the objects | the Boolean fails |

## Costs

A profile of three Edges and its revolution, O(1). The Boolean of the Body with a tool of two Faces: the boxes of the Faces of the Body against the two of the tool, O(Faces) box tests, and intersections only where a box meets; for a dome within its opening only the disc meets F, which the Boolean resolves as Faces that lie on each other. No allocation beyond those of the operations.

## UI

- **Module** `app/packages/ui/src/features/dome-feature.tsx`, `DOME_FEATURE`, registered in `features/registry.ts`; group `modify`, on the features tab.
- **Page** (section `dome.section`): the Face (a selection of one Face of a solid, hint `dome.faceHint`); the height (`MeasureField`, unit length, `dome.height`, marked invalid on `Parameter.LengthNotPositive`); elliptical (`CheckField`, `dome.elliptical`); recess (`DirectionToggle`, `dome.reverse`).
- **Preview:** the ghost preview with its modes (`ghostPreview`).
- **Complete** when a Face is chosen.

**i18n keys** (en; de):

| Key | en | de |
|---|---|---|
| `tip.dome` | Raise a dome on a circular planar face of a solid, a sphere cap or half an ellipsoid, or sink it in as a recess. | Auf einer kreisförmigen ebenen Fläche eines Volumenkörpers eine Kuppel errichten, als Kugelabschnitt oder Halbellipsoid, oder sie als Vertiefung einsenken. |
| `token.Dome` | Dome | Kuppel |
| `dome.section` | Dome | Kuppel |
| `dome.face` | Face | Fläche |
| `dome.faceHint` | Pick a circular planar face of a solid. | Kreisförmige ebene Fläche eines Volumenkörpers wählen. |
| `dome.height` | Height | Höhe |
| `dome.elliptical` | Elliptical | Elliptisch |
| `dome.reverse` | Recess | Vertiefung |
| `error.Parameter.DomeUnsupported` | A dome stands on a planar face bounded by one circle; {o0} is not one. | Eine Kuppel steht auf einer ebenen Fläche, die ein Kreis begrenzt; {o0} ist keine solche. |

## Translation of old files

The translator of old part files (today `pm-testing`, module `fwpart`) gets `"dome" => self.dome(f)`. Every field:

| Old field | In the earlier application | Translated |
|---|---|---|
| `id`, `name`, `num`, `suppressed`, the document's `rollback` | key, display name, number, suppression, rollback | as for every feature |
| `face` | the name of one Face, or null | `Builder::faces` for the name; exactly one Face, otherwise `TranslationError::Query`; null failed there (`MissingReference`) and writes no feature |
| `height` | mm, default 0 | `height`; an expression is not translated |
| `elliptical` | half ellipsoid | `elliptical` |
| `reverse` | recess | `reverse` |

The earlier application built the same tool (a revolved profile, its seam through the first Vertex of the Loop) and the same Boolean, so the shapes agree. Its normal was that of the Face at its centre, the one the Face faces, as here.

**Old errors.** A feature the old regeneration failed is suppressed by the translator when features follow it. For comparison:

| Old code | New |
|---|---|
| `MissingReference` | `Reference` |
| `InvalidValue` (height not above 0) | `Parameter.LengthNotPositive` |
| `InvalidValue` (recess, spherical, h > a) | built (open point 3) |
| `DomeUnsupported` | `Parameter.DomeUnsupported` |

## Tests

**Unit tests**: `Spheroid` (`pm-geometry`) against finite differences of its evaluation, its poles, and with equal semi-axes against the `Sphere` at sample points; revolve of a quarter ellipse about its axis gives a `Spheroid` and of a quarter circle a `Sphere` (`pm-operations`).

**Feature tests** (`pm-features`), volumes by hand:

| Case | Expected |
|---|---|
| cylinder r 10, height 20; dome h 5 on its top | 6283.185 + π · 5 · (300 + 25) / 6 = 7134.033 |
| the same, elliptical | 6283.185 + (2/3) π · 100 · 5 = 7330.383 |
| the same, h 10, spherical and elliptical | both 8377.580, both on a Sphere |
| the same, h 5, recess | 5432.337; elliptical 5235.988 |
| block 60 × 60 × 40 with a blind hole Ø20, depth 10, in its middle; recess h 15, spherical, in the floor of the hole | 144000 − 1000π − π · 15 · (300 + 225) / 6 = 136735.067 |
| the same block; dome h 5 on the floor of the hole | 141709.255 |
| the same block; dome h 15, spherical, on the floor | the cap runs into the wall of the hole; one solid, valid, its volume against the Boolean of the block with the hole and a ball built by hand |
| a planar Face bounded by a square | `DomeUnsupported` with the Face |
| a disc with a hole | `DomeUnsupported` |
| the dome Face keeps the name of the Face it replaced; a fillet on the rim after the dome resolves with the dome suppressed and not | – |

**Part tests** (`kernel/parts/dome`): the cases above as parts. The corpus of the earlier application has no part with a dome; parts of its users with domes, translated, are added when they come.

**Comparison checks** (for the user to run; none run here):

| # | Part and feature | Measure | Decides |
|---|---|---|---|
| D1 | cylinder r 10, height 20; Dome 5 on the top | volume 7134.033 | the sphere cap |
| D2 | the same, elliptical dome | volume 7330.383 | the half spheroid of height h |
| D3 | block 60 × 60 × 40 with a blind hole Ø20 depth 10; Dome 15, reverse, on the floor | builds (136735.067) or refuses | a recess wider than its opening |
| D4 | Dome on an elliptical Face, on a square Face (with and without "continuous dome") and on the cylindrical side of a boss | what it builds | the next stage of the domain |
| D5 | the block of D3; Dome 15 on the floor, not reversed | the shape where the cap meets the wall of the hole | the union with the wall |

## Open points

1. **The spheroid** is missing in the geometry; until it exists, an elliptical dome with h ≠ a fails with `Operation.Sweep.Unsupported`. Recommendation: build `Spheroid` with this feature; it also lets Revolve turn ellipses about their axes.
2. Recommendation: none of them in this stage; `DomeUnsupported` names the Face.
3. **A spherical recess with h > a** (D3): the earlier application refused it; by the rule it is a valid cavity wider than its opening. Recommendation: build it; old parts that relied on the refusal had the feature suppressed in translation.
4. **The token value**: 97 if nothing else takes it first; assigned when built.
5. **Several Faces** in one Dome: each is a tool of its own and one Boolean unites them all. Recommendation: `face` stays one reference in this stage; a list later changes only the file (`faces`, with `face` still read).
