# Fillet profiles: curvature continuous and chord width

Status: draft, not signed off.

This document specifies two cross sections of the fillet beside the circle and the conic: the curvature-continuous section (G2, optionally G3) with its `shape`, and the chord width. Both follow from the rule of [fillet-variable.md](fillet-variable.md), Principle 1: a cross section is a ball and a curve between the ball's contacts, and the profile chooses what fixes the ball and what the curve is. The conic of [conic-fillet.md](../conic-fillet.md) is the model: same ball, different curve. The chord width is the opposite case: same curve (the arc), different ball. A course of any of their values follows [fillet-variable.md](fillet-variable.md).

## Goal

**Old files.**

- **Curvature continuous** (`profile: "curvature"`), with `shape` (0.1 to 1, default 0.5) and `g3` (default false). The hint of the earlier application says: "the round runs into the faces without a jump in curvature. The radius is that of its middle; the springs lie further out than a circular fillet's. Shape 0.1–1: how much of the width is transition (0.1 nearly a circle with short transitions, 1 long, soft transitions). Corners where three rounds meet are tangent continuous only (G1)." The page also showed the distance of the springs (the contact lines) from the Edge. The corpus has 31 curvature-continuous fillets in 21 files, e.g. `tests/fixtures/fillet-g2-fading-along-two-rounds-joint.fwpart` and `tests/real-parts/classa-fillet-g2.fwpart`.
- **Chord width** (`profile: "chord"`): the field `radius` is the distance between the two contact lines, and "the radius follows the angle between the faces". The corpus has 1 (`tests/real-parts/classa-fillet-conic.fwpart`, F6).
- The translator rejects both today (`TranslationError::Unsupported`).

**Kernel today.** The fillet has the circular and the conic cross section (`BlendSection::Circular`, `Conic`). The conic folds only (extrusion and sweep of its arc); the procedural blend surface knows the circle and the chord of a chamfer.

**Goal.** Both profiles on every support and chain the constant fillet takes, with the old files' geometry, folded where the circle folds, and with no rule of the band changed.

## Principle

### 1. The profile chooses the ball and the curve

| Profile | The ball at a place | The curve between the contacts |
|---|---|---|
| circular | radius r | the arc of the ball |
| conic | radius r | the conic with rho, tangent to the supports ([conic-fillet.md](../conic-fillet.md)) |
| curvature continuous | radius R = r·q(shape), the spring ball | two transitions and a middle arc in the plane of the centre and the contacts, G2 (G3) to the supports |
| chord width | solved: its contacts lie w apart | the arc of the ball |

What fixes the ball (a radius, a width, a third support) and what the curve is (arc, conic, curvature continuous) are two independent choices. Every combination is defined by the same rule, and the kernel takes every one. Which the page offers is open point 3.

### 2. Curvature continuous

**The ball is the spring ball of radius R = r·q(shape); its contacts are the springs. The curve between them lies in the plane of the ball's centre and the springs. It consists of two transitions and a middle arc: the curvature of each transition runs from the normal curvature of its support at its spring to the curvature κ of the middle, and the two transitions together turn by shape·θ, θ being the turn of the whole section. The curve meets each support at its spring with the tangent and the curvature of the support's trace in that plane (with `g3` also with the rate of that curvature). q(shape) is defined so that at a right-angled Edge between planes the radius 1/κ of the middle is r.**

The construction, as the earlier application built it:

1. **Springs.** The spring ball at the place (the ball of the constant fillet of radius R, [fillet-variable.md](fillet-variable.md), Principle 2) touches the supports at A and B.
2. **Plane.** The plane of the centre and the springs contains the normal of each support at its spring, because the centre lies on it. Its trace on each support is therefore a normal section, and the curvature of the trace is the normal curvature k of the support in that direction; there is no correction by the angle of the plane. With `g3` the rate dk of that curvature by arc length is taken as well, from the third derivatives of the support.
3. **Layout.** The unknowns are the lengths L₀ and L₁ of the transitions and the curvature κ of the middle.
   - The curvature of transition i runs linearly by arc length from kᵢ to κ, so it turns by τᵢ = Lᵢ·(kᵢ + κ)/2. Its end, the joint Jᵢ, is the integral of its tangent (`gauss_legendre` of pm-numerics with `CURVATURE_LAYOUT_NODES` nodes).
   - Conditions: the centres of the middle arc seen from both joints are one point, κ·(J₀ − J₁) + m₀ − m₁ = 0 (mᵢ the unit normal at Jᵢ toward the centre), and τ₀ + τ₁ = shape·θ.
   - Three equations in three unknowns, solved by Newton from the circle of the same springs.
   - At shape 1 the middle has length zero and the transitions meet.
4. **Curve.** Each piece (transition, middle, transition) is a Hermite polynomial between the jets at its ends:
   - the degree is 5, or 7 with `g3`;
   - at a spring, the position, the unit tangent, k, and with `g3` dk;
   - at a joint, the position, the tangent, κ, and with `g3` a rate of 0;
   - the speeds at the ends are the lengths of the piece: L₀, the arc length of the middle (θ − shape·θ)/κ, and L₁.
   With the knots at the fractions of these lengths the curve is a C2 quintic B-spline: the speeds agree at the joints, and the second derivative there is the curvature times the normal on both sides. Its inner knots have multiplicity 3 (degree − 2), so the kernel's invariant of C2 NURBS holds (`Nurbs::from_c2_quintics`). With `g3` it is a C3 B-spline of degree 7 with inner knots of multiplicity 4.
5. **q(shape).** q(shape) = 1/ρ, where ρ is the middle radius that the layout gives on a right-angled wedge of planes with springs at distance 1. The value comes from the same layout function. It grows with the shape: 1.080 at 0.1, 1.416 at 0.5 and 1.870 at 1. On planes the springs lie R·cot(φ/2) from the Edge, φ being the angle between the Faces. At another angle the middle radius is not r: on a wedge of 60° with shape 0.5 it is 1.05·r.
6. **Beyond the springs** the section is its B-spline as the kernel continues a NURBS beyond its knots ([nurbs-extension.md](../nurbs-extension.md)). The band asks for it by at most one width (`Blended::section_range`), as it asks the conic for its reach.

**Why the band is G2 to its supports.** Along a spring curve the band and the support share a Curve and, being tangent, the normal along it. That fixes the second fundamental form of both in the direction of the spring curve and mixed with it. What is left is one number per point: the normal curvature across. The section and the trace of the support lie in one plane that holds the common normal, so their curvatures are the normal curvatures of the two Surfaces in that direction, and the layout makes them equal. With `g3` the same holds one order higher: the two planar curves agree in the rate of their curvature, and every derivative along the spring curve of what already agrees does too. The argument needs the plane of the section to cross the spring curve, which it does wherever the band has a width. It does not use the rate of the radius, so it holds for a course of r as well ([fillet-variable.md](fillet-variable.md), Principle 3). The band is not G2 across a cross section between two pieces: there the rules of [fillet-variable.md](fillet-variable.md), Principle 6, say where it is tangent.

Consequences:

- **The rim is a ball's.** The band's rim is the contact curves of the spring ball, so the walk, the wall, the caps and the mitres take the band as they take any band. The sewing does not know the kind of the section, as for the conic.
- **No cliff, no runout, no sphere.** The curve has no tangent at an Edge, so where the ball would roll along a cliff edge there is no section: a notch instead, as for the conic. At a runout the layout degenerates (all lengths go to 0): `CannotRunOut`, as for the conic. A corner of three blends is no sphere: `Unsupported.Vertex` until the corner patch (the vertex blend design, a draft) is built. The old application built a G1 corner there (open point 2).
- **It folds where the circle folds.** A straight Edge between planes gives an extrusion of the section's B-spline; rotation about an axis gives a sweep about it. This is exact: under the motion the springs, θ and the curvatures of the traces stay, so the section does.
- **Varying sections need the procedural surface.** Otherwise the section varies along the Edge, and the procedural surface must know the curvature-continuous section. It knows only circle and chord today, the same prerequisite as the conic's open point in [conic-fillet.md](../conic-fillet.md). Until then: `Unsupported.Surface`.
- **The band is wider than the circle's.** The springs lie farther out than the contacts of the circle of radius r, by the factor q, so `TooBig` comes at a smaller r than for the circle.
- **No layout.** Where Newton finds no lengths above 0 and no κ above 0 (a support that curves toward the band about as tightly as the middle would), the section does not exist: `TooBig` at the place.
- **Courses.** r may be a course ([fillet-variable.md](fillet-variable.md)); shape and `g3` are constant per feature, as in the old application. A course of the shape would change the spring ball as well as the curve.

### 3. Chord width

**The ball at a place is the ball whose contacts lie w apart: its radius is solved per place. On planes r = w / (2·sin(θ/2)), θ being the turn between the support normals. The curve is the arc of the ball, the frozen section of [fillet-variable.md](fillet-variable.md).**

- **The radius is an unknown.** The system of the cross section gets r as an unknown and |A − B|² = w² as an equation, as the old `free::Law::Width` did.
- **It folds where the circle folds.** Where the Edge and the supports share a symmetry, the angle is constant along the Edge, so r is constant: a cylinder or a torus with the r solved at one place. On planes at a right angle, chord width w is the circle of radius w/√2: the special case, tested against the general one.
- **Its size is its width.** The minimum size of the band is asked of w itself. The lever of the decisions of phase A at a Vertex is w / (2·sin(θ/2)) with the opening θ of the Edge there.
- **It cannot run out.** Where the supports become tangent, θ → 0 and r → ∞: the band keeps its width and cannot close. That is `CannotRunOut`, row 13 of the run-out design, which today names the sections without a ball. On real parts the ball stops fitting before (`TooBig`).
- **The section is the ball's arc.** A cliff edge is rolled along with the contacts w apart, the contact on the Edge being the Edge point. A corner of three chord-width blends is a sphere where the pieces at the Vertex are constant with one radius (e.g. equal widths at a corner of a box).
- **The radius varies with the angle, not with a course.** So the band is creased across a cross section where the rate of the angle between the supports jumps (a joint onto a Face of another curvature), by the rule of [fillet-variable.md](fillet-variable.md), Principle 6. Where the angle is constant along the chain, as on every extruded profile, it is not.
- **Courses.** w may be a course. The old variable chord width converted its two widths to radii once, with the angle at the middle of the Edge. The course of w is exact, and equal to the old where the angle along the Edge is constant.

### 4. What the operation asks the section

Today the operation asks three questions in three places: `BlendSection::rolls_a_ball` (the runout in `check_for` of phase A, and the cliff edge at two places of phase B), `BlendSection::is_chord` (the corner of a chamfer), and `Blended::contacts_tangential` of the folded blend (smooth Edges to the supports). The sphere corner asks `constant_size()`. The chord width has a ball but cannot run out, so `rolls_a_ball` splits into two questions:

| Section | `is_ball_arc`: the section is the arc of its ball (cliff edge, sphere corner) | `shrinks_where_tangent`: it closes in a point where the supports become tangent (runout) | `is_chord` | `contacts_tangential` |
|---|---|---|---|---|
| circle | yes | yes | no | yes |
| conic | no | no | no | yes |
| curvature continuous | no | no | no | yes |
| chord width | yes | no | no | yes |
| full round ([fillet-full-round.md](fillet-full-round.md)) | yes | yes | no | yes |
| chamfer | no | no | yes | no |

Every place that asks `rolls_a_ball` today asks the one of the two that it means: the cliff edge and the sphere ask `is_ball_arc`, the runout asks `shrinks_where_tangent`. Each answer follows from the two choices of Principle 1: `is_ball_arc` from the curve, `shrinks_where_tangent` from the curve and from what fixes the ball.

### 5. The section as a type

Today's `BlendSection` mixes the two choices in one list (`Circular`, `Chamfer`, `Conic`). With the curvature section, the chord width and the full round as three more variants, every question above and every `match` would name six kinds, and the combinations (a chord width with a conic) would be variants again. So the type follows Principle 1:

```
BlendSection::Ball { size: BallSize, curve: BallCurve } | BlendSection::Chamfer(Law, Law)
BallSize::Radius(Law) | Width(Law) | Touching(BlendSupport)
BallCurve::Arc | Conic { rho: Law } | Curvature { shape: f64, g3: bool }
```

This refactor comes before any of the three is built. It changes every `match` on `BlendSection` in pm-geometry, pm-geometric-algorithms and pm-operations (`definition.rs`, `trace.rs`, `cap.rs`, `reblend.rs`). No result changes, and every part test keeps its counters.

## How the signed-off rules take the profiles

| Rule | Curvature continuous | Chord width |
|---|---|---|
| The band is closed before it is sewn (the bottom-up construction) | unchanged: the rim is the spring ball's contact curves | unchanged |
| Chain end, cap points P (the chain end design) | unchanged with the spring ball (R) | unchanged with the ball of the place (r solved there) |
| Joint and Proposal G (the blend joint design) | unchanged; the gap is measured with R | unchanged with r at the Vertex |
| Runout (the run-out design) | `CannotRunOut` (row 13), as the conic | `CannotRunOut`: row 13 names "a cross section without a ball", and has to name "a cross section that does not shrink where the supports become tangent" instead |
| Overflow | notch, no cliff (as the conic) | the table, cliff included |
| Sphere corner | none: `Unsupported.Vertex` | where the pieces at the Vertex are constant with one radius |
| Folding | extrusion or sweep of the section | cylinder or torus |

## Cases

| No. | Case | Curvature continuous | Chord width |
|---|---|---|---|
| 1 | straight Edge between planes | extrusion of the section, exact | cylinder of r = w/(2·sin(θ/2)) |
| 2 | Edge about an axis between surfaces of revolution about it | sweep of the section, exact | torus |
| 3 | the sweep would come within `ON_AXIS` of the axis | not folded, as the conic: `Unsupported.Surface` until the procedural surface knows the section | as the circle |
| 4 | Edge and supports without symmetry | procedural; `Unsupported.Surface` until the procedural surface knows the section | procedural, r solved per station |
| 5 | a curved support (cylinder) | the spring's jet takes the cylinder's normal curvature: G2 to it | as the circle |
| 6 | no layout (a support that curves toward the band about as tightly as the middle) | `TooBig` at the place | – |
| 7 | the supports become tangent along the Edge | `CannotRunOut` | `CannotRunOut` |
| 8 | the contact runs off a Face toward a sharp Edge (cliff) | notch | cliff, the ball rolls along the Edge with the contacts w apart |
| 9 | two blends meet at a Vertex | mitre or cap, as for any section | as for the circle |
| 10 | three or more blends at a Vertex | `Unsupported.Vertex` | sphere where the pieces are constant with one radius, else `Unsupported.Vertex` |
| 11 | a change of support across a smooth Edge, an older round rebuilt | procedural (as case 4) | as the circle |
| 12 | shape at 1 | two transitions, no middle | – |
| 13 | shape near 0.1 | short transitions, near the circle of radius ρ between springs of a ball slightly larger than r | – |
| 14 | `g3` | degree 7, the rate of curvature continuous at the springs and joints | – |
| 15 | a course of r or w | [fillet-variable.md](fillet-variable.md); procedural | [fillet-variable.md](fillet-variable.md) |
| 16 | shape outside [0.1, 1] | `CurvatureShapeOutOfRange` | – |
| 17 | w ≤ 0 | – | `LengthNotPositive` |
| 18 | w not certainly above the minimum size | – | `TooSmall` |
| 19 | the angle between the supports changes its rate at a joint | – | a joint with a common cross section; the Edge between the two Faces smooth where measured so |
| 20 | chord width with a conic or a curvature-continuous curve | – | the ball of the width, the curve between its contacts; folded where it folds |

## Feature definition

```
FilletKind::Sets { sets: Vec<FilletSet>, size: SizeKind, cross_section: FilletCrossSection, transition }
SizeKind::Radius | SizeKind::ChordWidth
FilletCrossSection::Circular | Conic { rho } | Curvature { shape: f64, g3: bool }
FilletSet { targets, size: f64, controls }
```

| Field | Meaning | Range, unit | Default |
|---|---|---|---|
| `size` | what `SizeKind` says: the radius, or the distance between the contact lines (chord width) | mm, > 0 | 1 (today's `DEFAULT_FILLET_RADIUS`) |
| `SizeKind` | whether `size` is a radius or a chord width | – | `Radius` |
| `Curvature::shape` | the share of the turn of the section that the transitions take | [`CURVATURE_SHAPE_MIN`, `CURVATURE_SHAPE_MAX`] = [0.1, 1] | `DEFAULT_CURVATURE_SHAPE` = 0.5 |
| `Curvature::g3` | whether the rate of curvature is continuous too | – | false |

**Constants.**

- `CURVATURE_SHAPE_MIN` = 0.1 is the lower end of the range of the earlier application, kept so that its files keep their meaning. Below it the transitions turn by less than a twentieth of the section each.
- `CURVATURE_SHAPE_MAX` = 1: the transitions take the whole turn and the middle has length zero; beyond it the middle would turn backwards.
- `DEFAULT_CURVATURE_SHAPE` = 0.5: the default of the earlier application, half of the turn in the transitions.
- `CURVATURE_LAYOUT_NODES` = 16: the nodes of the Gauss–Legendre rule over a transition, the number of the earlier application. The tangent of a transition turns by at most shape·θ < π over it, and the rule of 16 nodes integrates the sine and the cosine of a quadratic of that range to rounding; it lives in pm-geometry with the layout.
- The three of the shape live in pm-features beside the conic's range.

**Renaming.** `FilletSet::radius` becomes `size`, because for a chord width it is not a radius, and it is renamed together with the chord width, so that no file is written with a width named radius. The file reads `radius` from files written before. The parameter `FeatureParameter::Radius(set)` becomes `Size(set)`.

**Regeneration and naming.** As for the circular fillet. The Faces are named `Blend`, `Corner` and `End` as today, since the profile does not change the cells.

## Algorithm

### Steps

1. **Feature.**
   - The size is > 0 (`LengthNotPositive`) and the shape lies in its range (`CurvatureShapeOutOfRange`, compared exactly with the given constants).
   - The section passed to the operation is `BlendSection::Ball { size: BallSize::Radius(r·q(shape)) or Width(w), curve: BallCurve::Arc, Conic { rho } or Curvature { shape, g3 } }`. For the curvature-continuous section the feature passes r, and the section converts it to R once, in `BallSize::of_curvature` (one conversion in one place).
2. **Phase A.** Unchanged: the ball of the place, with R or with r solved from w.
3. **Phase B, folded.**
   - `folded_blend` builds the section at one place: `CurvatureArc::layout` for the curvature-continuous section, the arc for the chord width.
   - It extrudes or sweeps that section as it does the conic.
4. **Phase B, procedural.** The procedural `BlendSurface` evaluates the curve of the section at each station:
   - the arc for the circle and the chord width;
   - the layout and the Hermite pieces for the curvature-continuous section, with v the fraction of the section's arc length, so that the section is C2 in v at every u.
   The fit along u gets the derivatives of the layout by the implicit function theorem (one solve with the layout's Jacobian per order).
5. **Phase C.** Unchanged.

### Stages

1. **The refactor of `BlendSection`** (Principle 5), with `is_ball_arc` and `shrinks_where_tangent`.
2. **Chord width:** folded and procedural (the procedural surface knows the arc).
3. **Curvature continuous, folded:** extrusion and sweep. This opens the old files whose fillets fold.
4. **The procedural surface for every `BallCurve`:** the conic and the curvature-continuous section on supports without symmetry, built once for both ([conic-fillet.md](../conic-fillet.md), "Open").

### New and changed functions, by crate

| Crate | Function or type | What |
|---|---|---|
| pm-geometry | `CurvatureArc` (module `blend_curvature`, beside `blend_conic`): `layout(springs, jets, θ, shape, g3) -> Result<CurvatureArc, LayoutError>`, `to_nurbs()`, `eval(v)` | new: the section of Principle 2 |
| pm-geometry | `curvature_spring_ratio(shape)`: q(shape) from the layout on the right-angled wedge | new |
| pm-geometry | `CrossShape::Curvature(CurvatureArc)` | new, beside `Arc`, `Conic` and `Chord` of the folded blend |
| pm-geometry | `BlendSection::Ball { size: BallSize, curve: BallCurve }` with `BallSize::{Radius(Law), Width(Law), Touching(BlendSupport)}`, `BallCurve::{Arc, Conic { rho: Law }, Curvature { shape, g3 }}`, beside `Chamfer(Law, Law)` | the refactor of Principle 5 |
| pm-geometry | `BlendSection::is_ball_arc`, `shrinks_where_tangent` instead of `rolls_a_ball`; `contacts_tangential` of the section, which `Blended::contacts_tangential` asks | changed (Principle 4) |
| pm-geometry | `Surface::folded_blend`: extrusion and sweep of a curvature section, the cylinder and torus of a chord width | changed |
| pm-geometric-algorithms | `blend_build`: r as an unknown with \|A − B\|² = w² | new equation |
| pm-geometric-algorithms | `BlendSurface`: the conic and the curvature section across | changed (shared with the conic) |
| pm-operations | every `rolls_a_ball` asks the question of Principle 4 (`check_for` in `definition.rs`, two places in `trace.rs`) | changed |
| pm-features | `SizeKind`, `FilletCrossSection::Curvature`, the constants, `ParameterError::CurvatureShapeOutOfRange` | new |
| pm-protocol, pm-api | the same; `size` read from `radius` in files written before | changed |

Nothing new is needed in pm-numerics: the quadrature of a transition is `gauss_legendre`.

### Tolerances

| Quantity | Kind | Comparison | `Within` |
|---|---|---|---|
| shape against its range | a given number | `compare_exact` ("the shape as given against the range of the feature") | – |
| the layout's residual: turns, and gaps times κ | dimensionless | Newton to `CORRECTOR_TARGET` over R, the size of the section | – (converged) |
| L₀, L₁ and κ positive | lengths and a curvature, measured | `classify(Lᵢ, LINEAR_RESOLUTION)`, `classify(κ·R, PARAMETER_RESOLUTION)`; at shape 1 the middle has the length 0 by construction and is not asked | no layout: `TooBig` at the place, a clean failure |
| the turn θ against 0 (runout) | angle times lever | as the opening of every blend: `classify(θ · R, tol)` with the tolerance of the Edge | `CannotRunOut` |
| \|A − B\| against w | length | Newton to `CORRECTOR_TARGET` | – (converged) |
| the chord width's r against the largest size that fits | length | as `TooBig` for the circle | as for the circle |

### Representation of the surfaces

- **Folded curvature continuous:** an extrusion (`Surface::Extrusion`) or a sweep (`Surface::Sweep`) of the section's C2 quintic (C3 septic) B-spline, which reproduces the old Bézier pieces exactly. The old application placed the inner knots at shares fixed by the shape with multiplicity of the degree (C0 in the parameter); the curve is the same.
- **Folded chord width:** a cylinder or a torus.
- **Procedural:** the `BlendSurface` with the curve of the section, fitted as today.

## Contracts

- **`CurvatureArc::layout`.**
  - Preconditions: finite jets; θ in (0, π); shape in [`CURVATURE_SHAPE_MIN`, `CURVATURE_SHAPE_MAX`].
  - Postcondition: a curve from A to B, tangent to the supports and with their normal curvatures at A and B (with `g3` their rates), turning by θ, with transitions that turn by shape·θ together.
  - Errors: `LayoutError::NoLayout` where Newton does not converge, or where a length or κ is not positive (case 6).
  - Invariant of the result: L₀, L₁ > 0, κ > 0; the B-spline is C2 (C3).
- **`curvature_spring_ratio(shape)`.**
  - Precondition: the shape in its range.
  - Postcondition: q ≥ 1, increasing in the shape, and 1/q is the layout's middle radius on the right-angled wedge with springs at distance 1.
  - Cost: one layout; the feature asks it once per regeneration.
- **The chord-width ball.**
  - Precondition: w > 0.
  - Postcondition: |A − B| = w within the corrector target.
  - Error: no ball where the supports do not open (`CannotRunOut`).
- **The feature.** The errors of today's fillet, plus `CurvatureShapeOutOfRange`.

## Costs

| Item | Circle | Curvature continuous | Chord width |
|---|---|---|---|
| section | closed form | the layout: Newton on 3 unknowns, a few steps, each step two transitions integrated over `CURVATURE_LAYOUT_NODES` nodes and once more per column of the Jacobian: some hundreds of sine and cosine evaluations | the circle with r from one more equation |
| folded surface | cylinder or torus | extrusion or sweep of a 3-piece quintic (12 control points; 16 for the septic) | cylinder or torus |
| phase C on a folded band | closed forms against planes and cylinders | intersections with a NURBS extrusion (curve against plane) or sweep: more than closed forms, far less than a fitted surface | as the circle |
| procedural | the march and the fit | the same, plus the layout and its derivatives per station | the same, one more unknown |

## UI

- **Size kind** (`fillet.size`): "Radius" or "Chord width". The size field of each set is labelled `fillet.radius` or `fillet.chordWidth`.
- **Cross section**: a third choice "Curvature continuous" (`fillet.crossSection.curvature`) beside circular and conic, with:
  - a shape slider from `CURVATURE_SHAPE_MIN` to `CURVATURE_SHAPE_MAX` in steps of `CURVATURE_SHAPE_STEP` (`fillet.shape`);
  - a G3 check box (`fillet.g3`);
  - a note with the distance of the springs from the Edge (`fillet.springDistance` with `{d}` and `{a}`). The kernel reports it per set at the middle of its first Edge, with the angle there: `Previewed.fillet.springs: Vec<SpringView { set, distance, angle }>` (the view of [fillet-variable.md](fillet-variable.md)). The UI does not compute it, unlike the old application.
  - the hint `fillet.curvatureHint`.
- **Chord width hint:** `fillet.chordHint`.
- New constant of the page: `CURVATURE_SHAPE_STEP` = 0.01, a hundredth of the range, as `CONIC_RHO_STEP`.

**i18n keys**, each in `en.ts` and `de.ts`:

- **Labels:** `fillet.size`, `fillet.size.radius`, `fillet.size.chordWidth`, `fillet.chordWidth`, `fillet.chordHint`, `fillet.crossSection.curvature`, `fillet.shape`, `fillet.g3`, `fillet.springDistance`, `fillet.curvatureHint`.
- **Errors:** `error.Parameter.CurvatureShapeOutOfRange`.

The old English texts are a starting point; the hint must not say "the radius is that of its middle" without "at a right-angled edge".

## Translation of old files

In `Builder::fillet` (`kernel/crates/testing/src/fwpart/solids.rs`):

| Old field | New |
|---|---|
| `profile: "curvature"` | `FilletCrossSection::Curvature { shape, g3 }`, `SizeKind::Radius` |
| `shape` | as given (default 0.5); a value out of range is kept, and the feature fails with `CurvatureShapeOutOfRange` as the old failed with `err.filletShape` |
| `g3` | default false |
| `radius` | `size`: the old middle radius (at a right angle) |
| `profile: "chord"` | `SizeKind::ChordWidth`, `FilletCrossSection::Circular`; `radius` is the width |
| `multiSize`, per-edge `radius` | ignored: the old regeneration ignored them (they were values of the page only) |
| `filletType: "variable"` with these profiles | [fillet-variable.md](fillet-variable.md): a course of r (shape and `g3` constant) or of w |
| an unknown profile | `TranslationError::Unsupported`, as today |

No field from `located` is needed beyond the Edges, which every fillet uses.

**Known differences.**

- A corner where three curvature-continuous fillets meet was a G1 corner in the old application. It is `Unsupported.Vertex` here until the corner patch is built, so those of the 31 fillets fail at that feature (open point 2). The part test lists them.
- The old error `blendG2TooLargeMax` named the largest radius that fits, found by halving the radius up to a fixed number of times, each a whole blend. The kernel reports the place (`TooBig(edge, t)`). A search for the largest size is a tool of its own and not part of this design.

## Tests

### Unit tests

- **`CurvatureArc::layout`:**
  - on a right-angled wedge of planes with springs at distance q(shape): middle radius 1;
  - G2 at the joints and the springs: the curvature from both sides within the parameter resolution times the scale; with `g3` the rate as well;
  - the turn of the transitions is shape·θ;
  - symmetric on a symmetric wedge;
  - at shape 1 two pieces;
  - on a support with curvature (a cylinder) the curvature at the spring is the cylinder's normal curvature;
  - `NoLayout` for a support that curves toward the band more than κ allows.
- **`to_nurbs`:**
  - a C2 quintic (`c2_quintic_layout` holds);
  - equal to the Hermite pieces at sample points;
  - the septic C3 with `g3`.
- **`curvature_spring_ratio`:** increasing; 1.080, 1.416 and 1.870 at the shapes 0.1, 0.5 and 1; the spring distance on planes R·cot(φ/2) at 90° and 60° (the old test `spring_distance_shown_is_measured`).
- **The band is G2 to a support:** on the folded and on the procedural surface, the normal curvature of the band across a spring curve equals that of the support there, at samples along it, on a plane and on a cylinder; with `g3` its rate.
- **Chord width:**
  - r = w/(2·sin(θ/2)) on planes;
  - |A − B| = w at every station on an Edge whose angle varies (a cylinder meeting an inclined plane);
  - `CannotRunOut` where the supports become tangent.
- **The predicates of Principle 4** for every section, and the refactor: every existing test of `BlendSection` with the new type.

### Part tests

Each one has its special case run against the general case where both exist.

1. **One Edge of a block, curvature continuous, shape 0.5.**
   - G2 and G3: an extrusion.
   - Volume: the length times the area between the section and the corner (closed form for a polynomial curve, by Green's theorem).
   - The springs at R from the Edge.
2. **The rim of a hole, curvature continuous:** a sweep.
3. **The top chain of a D-shaped block** (line, arc, line), curvature continuous: folded pieces, smooth Edges between them.
4. **A corner of a cube with three curvature-continuous fillets:** `Unsupported.Vertex`.
5. **One Edge of a block, chord width w:** equal in counts and volume to the circle of radius w/√2.
6. **A boss on an inclined plane, chord width:** the contact lines w apart all round (procedural).
7. **The 31 curvature-continuous and the 1 chord-width fillets of the old corpus:** counts and volume. The fillets with corners of three are listed as expected failures.

## Open points

1. **What the page calls "radius" and which shape is the default.** The old files fix both for themselves: the radius is the middle radius at a right angle, the springs those of the ball r·q(shape), and the default shape is 0.5. For new fillets the reference may mean something else: one fixed shape, and a middle radius that is r at every angle. A middle radius held at every angle would be one more way to fix the ball (solved, like the chord width) and can be added by the same rule.
2. **Corners of three curvature-continuous fillets.** They are `Unsupported.Vertex` until the corner patch of the vertex blend design exists, which then has to take a section that is not a ball's arc. This is a regression against the old application's G1 corners for some of the 31 fillets. Recommendation: accept, list the files, and take the curvature section into the design of the corner patch.
3. **Which combinations the page offers.** The kernel takes every pair of `SizeKind` and `FilletCrossSection`.

## Links to add

- [README.md](../../README.md): the fillet in the feature list, curvature continuous and chord width, with a link here.
- [conic-fillet.md](../conic-fillet.md), "Open": the procedural surface for non-circular sections is shared with the curvature section, and `rolls_a_ball` splits (Principle 4).
- The run-out design, row 13: the chord width and the curvature section; the row names the sections that do not shrink where the supports become tangent.
- The bottom-up construction, the sphere corner: `is_ball_arc`.
