# Fillet profiles: curvature continuous and chord width

**Status.** Signed off. The chord width, constant-ρ conic and folded curvature section are built. The [revised Stage 4 G2 plan](fillet-curvature.md) was signed off by the user on 2026-12-15 and governs the procedural curvature section. The exact station and transverse prototype are built. [A reversal on the wedge grid](fillet-curvature.md#where-the-grid-fails) blocks integration. Procedural G3 remains outside this stage.

This document specifies two cross sections of the fillet beside the circle and the conic: the curvature-continuous section (G2, optionally G3) with its `shape`, and the chord width. Both follow from the rule of [fillet-variable.md](fillet-variable.md), Principle 1: a cross section is a ball and a curve between the ball's contacts, and the profile chooses what fixes the ball and what the curve is. The conic of [conic-fillet.md](conic-fillet.md) is the model: same ball, different curve. The chord width is the opposite case: same curve (the arc), different ball. A course of any of their values follows [fillet-variable.md](fillet-variable.md).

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
| conic | radius r | the conic with rho, tangent to the supports ([conic-fillet.md](conic-fillet.md)) |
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
6. **Beyond the springs** each end piece continues as its own polynomial (`Segment::continued_over`), so the section with its reach is still one B-spline in the knots of its pieces. The reach at each end is `CURVATURE_REACH` (half, as `CONIC_REACH`) of the length of the transition there, and halved up to `CONIC_REACH_HALVINGS` times until the curve with its reach stays regular and, about an axis, off the axis (`CurvatureArc::within`). The band asks for it within that reach (`Blended::section_range`), as it asks the conic for its own. A reach of one width, as first written here, lets the quintic of a short transition curl back on itself; the share of the transition is what keeps the continuation close to the section.

**Why the exact band is G2 to its supports.** Along a spring curve the band and the support share a Curve and, being tangent, the normal along it. That fixes the second fundamental form of both in the direction of the spring curve and mixed with it. What is left is one number per point: the normal curvature across. The section and the trace of the support lie in one plane that holds the common normal, so their curvatures are the normal curvatures of the two Surfaces in that direction, and the layout makes them equal. With `g3` the same holds one order higher: the two planar curves agree in the rate of their curvature, and every derivative along the spring curve of what already agrees does too. The argument requires the spring tangent and the tangent across the section to span the common tangent plane. Verify this independence wherever the band is used. The argument also holds for a radius course because it does not depend on the rate of the radius. A fitted band must establish these contact properties within tolerance over the full intervals. At a join between pieces, apply the [one-sided section and derivative checks](fillet-curvature.md#construction-and-boundary-cases) before assuming a common section under [Principle 6](fillet-variable.md#6-where-the-band-is-tangent-across-a-cross-section-and-where-it-creases).

Consequences:

- **The rim is a ball's.** The band's rim is the contact curves of the spring ball, so the walk, the wall, the caps and the mitres take the band as they take any band. The sewing does not know the kind of the section, as for the conic.
- **No cliff, no sphere.** The curve has no tangent at an Edge, so where the ball would roll along a cliff edge there is no section: a notch instead, as for the conic. A corner of three blends is no sphere: `Unsupported.Vertex` until the corner patch (the rule of a blend at a Vertex, a draft) is built. The old application built a G1 corner there (open point 2).
- **It runs out.** Where the supports become tangent, the contacts of the spring ball come together and the section closes with them ([Principle 6](#6-the-section-where-the-blend-runs-out)).
- **It folds where the circle folds.** A straight Edge between planes gives an extrusion of the section's B-spline; rotation about an axis gives a sweep about it. This is exact: under the motion the springs, θ and the curvatures of the traces stay, so the section does.
- **Varying sections need the procedural surface.** Otherwise the section varies along the Edge, and the procedural surface must know the curvature-continuous section: as a net of its control points ("Stage 4: the procedural surface of every section"), designed and not built. Until then: `Unsupported.Surface`.
- **The band is wider than the circle's.** The springs lie farther out than the contacts of the circle of radius r, by the factor q, so `TooBig` comes at a smaller r than for the circle.
- **No layout.** Where Newton finds no lengths above 0 and no κ above 0 (a support that curves toward the band about as tightly as the middle would), the section does not exist: `TooBig` at the place.
- **Courses.** r may be a course ([fillet-variable.md](fillet-variable.md)); shape and `g3` are constant per feature, as in the old application. A course of the shape would change the spring ball as well as the curve.

### 3. Chord width

**The ball at a place is the ball whose contacts lie w apart: its radius is solved per place. On planes r = w / (2·sin(θ/2)), θ being the turn between the support normals. The curve is the arc of the ball, the frozen section of [fillet-variable.md](fillet-variable.md).**

- **The radius is an unknown.** The system of the cross section gets r as an unknown and |A − B|² = w² as an equation, as the old `free::Law::Width` did.
- **It folds where the circle folds.** Where the Edge and the supports share a symmetry, the angle is constant along the Edge, so r is constant: a cylinder or a torus with the r solved at one place. On planes at a right angle, chord width w is the circle of radius w/√2: the special case, tested against the general one.
- **Its size is its width.** The minimum size of the band is asked of w itself. The lever of the decisions of phase A at a Vertex is w / (2·sin(θ/2)) with the opening θ of the Edge there.
- **It cannot run out.** Where the supports become tangent, θ → 0 and r → ∞: the band keeps its width and cannot close. That is `CannotRunOut`, row 13 of the rule of the run-out of a blend, which today names the sections without a ball. On real parts the ball stops fitting before (`TooBig`).
- **The section is the ball's arc.** A cliff edge is rolled along with the contacts w apart, the contact on the Edge being the Edge point. A corner of three chord-width blends is a sphere where the pieces at the Vertex are constant with one radius (e.g. equal widths at a corner of a box).
- **The radius varies with the angle, not with a course.** So the band is creased across a cross section where the rate of the angle between the supports jumps (a joint onto a Face of another curvature), by the rule of [fillet-variable.md](fillet-variable.md), Principle 6. Where the angle is constant along the chain, as on every extruded profile, it is not.
- **Courses.** w may be a course. The old variable chord width converted its two widths to radii once, with the angle at the middle of the Edge. The course of w is exact, and equal to the old where the angle along the Edge is constant.

### 4. What the operation asks the section

Today the operation asks three questions in three places: `BlendSection::rolls_a_ball` (the runout in `check_for` of phase A, and the cliff edge at two places of phase B), `BlendSection::is_chord` (the corner of a chamfer), and `Blended::contacts_tangential` of the folded blend (smooth Edges to the supports). The sphere corner asks `constant_size()`. The chord width has a ball but cannot run out, so `rolls_a_ball` splits into two questions:

| Section | `is_ball_arc`: the section is the arc of its ball (cliff edge, sphere corner) | `shrinks_where_tangent`: it closes in a point where the supports become tangent (runout) | `is_chord` | `contacts_tangential` |
|---|---|---|---|---|
| circle | yes | yes | no | yes |
| conic | no | yes | no | yes |
| curvature continuous | no | yes | no | yes |
| chord width | yes | no | no | yes |
| full round ([fillet-full-round.md](fillet-full-round.md)) | yes | yes | no | yes |
| chamfer | no | no | yes | no |

Every place that asks `rolls_a_ball` today asks the one of the two that it means: the cliff edge and the sphere ask `is_ball_arc`, the runout asks `shrinks_where_tangent`. Each answer follows from one of the two choices of Principle 1: `is_ball_arc` from the curve, `shrinks_where_tangent` from what fixes the ball ([Principle 6](#6-the-section-where-the-blend-runs-out)).

### 5. The section as a type

Today's `BlendSection` mixes the two choices in one list (`Circular`, `Chamfer`, `Conic`). With the curvature section, the chord width and the full round as three more variants, every question above and every `match` would name six kinds, and the combinations (a chord width with a conic) would be variants again. So the type follows Principle 1:

```
BlendSection::Ball { size: BallSize, curve: BallCurve } | BlendSection::Chamfer(Law, Law)
BallSize::Radius(Law) | Width(Law) | Touching(BlendSupport)
BallCurve::Arc | Conic { rho: Law } | Curvature { shape: f64, g3: bool }
```

A chamfer of two lengths, or of a length and an angle, is a third kind beside these two, `BlendSection::EdgeChord` ([chamfer-lengths.md](chamfer-lengths.md)): it has neither a ball nor offsets, and its answers in the table above are those of a chamfer.

This refactor comes before any of the three is built. It changes every `match` on `BlendSection` in pm-geometry, pm-geometric-algorithms and pm-operations (`definition.rs`, `trace.rs`, `cap.rs`, `reblend.rs`). No result changes, and every part test keeps its counters.

### 6. The section where the blend runs out

**The section of a ball of a given radius closes where the supports become tangent, whatever its curve. The section of a given width does not.**

Let θ be the turn of the section, R the radius of its ball and w the distance of its two contacts. Towards a place where the supports become tangent θ goes to 0, and with a given radius w goes to 0 as R·θ.

| Section | Its size there | Its curve in the limit |
|---|---|---|
| circle | w → R·θ | the curvature 1/R |
| conic with the weight q = rho/(1 − rho) | w → R·θ, the shoulder at rho·R·θ²/4 over the chord | the same conic in the frame of its triangle: the curvature 1/(q²·R) at both contacts and q/R in the middle |
| curvature continuous | its three lengths tend to finite shares of R·θ | the layout in those shares, with a finite middle curvature κ: at the shape 0.5 between walls of one normal curvature k towards the ball 1/(κ + k) + 1/(2κ) = R |
| chord width | w stays, R → ∞ | none |

**Before the end nothing changes.** Every section is solved as anywhere. A conic is tangent to both walls there, and a curvature-continuous section has their normal curvatures as well, however thin it is.

**At the point itself** the band, the Edge and both walls share one tangent plane. There is no single curvature: the walls have two different curvature forms at that point, or they would stay tangent, and the band takes each of them along its own contact Curve. The normal curvatures of the band stay bounded up to the point.

**The rule of the ends:**

| At the end | Circle | Conic, curvature continuous | Chord width, chamfer |
|---|---|---|---|
| One contact Curve meets the Edge while the Faces still open | The section solved there closes the band: in its Vertex, or in an Edge on the Face of the other contact where it is surely longer than the minimum size | the same. A conic is solved only down to a chord of 10⁻⁴ mm (`MIN_CHORD_WIDTH`); an end with a shorter one is refused with `Unsupported.RunOut` | `CannotRunOut` |
| Both contact Curves meet the Edge in a point where the Faces are tangent | The band closes in the limit of its section | A conic closes in a [pole](#the-pole). A curvature-continuous section is refused with `Unsupported.RunOut` before its fit starts ([open point](#open-curvature-continuous-sections-that-run-out)) | `CannotRunOut` |

#### The pole

**Only the circle keeps its curvature across while it shrinks.** Its Surface is a tube, of which the band is a part that gets narrower: the tube goes on regularly through the point, and the band is trimmed out of it. Every other section is a curve scaled to its chord, so the whole Surface shrinks to the point with it and has no regular continuation there. It is a net whose last row of controls is one point.

**One rule closes every section that shrinks** ([`CurvatureStrip::closed_at`](../kernel/crates/geometry/src/blend_curvature/tip.rs)):

It asks only for a strip of sections and not for their kind. Today the conic uses it.

1. The sections are solved and fitted as anywhere, up to a last one with a chord between 10⁻⁴ mm (`MIN_CHORD_WIDTH`) and twice that.
2. One closing row goes from there to the point. It starts with the last section and its first two derivatives along the Edge.
3. The left contact Curve runs into the point on its support. The offset of every other control from it is dᵐ times a quadratic in the distance d to the end. m is the order to which the chord vanishes: 1 where the opening vanishes linearly, 2 where it does so quadratically. It is read from the last section as d·w′/w, and an end that is neither is refused.
4. The contact of the closing row is proven on both supports as for every row, with one difference: a direction across the band has no meaning in the pole, so the proof bounds how far the band rises over the tangent plane of the support, a length, in place of an angle.

The bulge of so narrow a section over its chord is w²/(8R), far below the accuracy of the fit, so the closing row needs no solved sections of its own.

A conic is held for this as a rational net, quintic along the Edge and quadratic across it, which is the same Surface as its fitted vectors M, X and Y. Its contacts are proven to the first order only, because the curvature of a conic at its ends is its own.

**What has no pole.** A chord width and a chamfer keep their width and cannot close. A curvature-continuous section with G3 is not built as a net at all: the motion of its curvature rate needs fourth derivatives of the supports, and Surfaces give three. On supports along which it does not fold it is refused with `Unsupported.Surface`, at a run-out as anywhere else ([the cases](fillet-curvature.md)).

#### Open: curvature-continuous sections that run out

The construction of the pole takes them as it takes a conic, but it is not in use for them: the check of the Edge refuses them with `Unsupported.RunOut` where both contact Curves meet in a point, before a fit starts. What was measured with the construction switched on:

| Case | Result |
|---|---|
| Ball of 2 mm between two tubes of radius 24 mm in a T, shapes 0.2, 0.5 and 0.8 | builds; the band lies within 1.3·10⁻⁷ mm of the tubes up to the point |
| Ball of 0.3 mm between the same tubes | refused: the proof that the net has a single inverse does not hold between two of its patches |
| Ball of 2 mm between two extrusions of a quintic that become tangent to a wall | no result; the fit was stopped after about 6 minutes, in the proof of its rows |

The cause of the long fit is not known. The refusal is one condition in the check of the Edge (`check_for`) and one at the start of the build of the blend.

The first row of the table of the ends is the common one beside a fitted Face. A fill holds the tangent plane of its neighbour within a tolerance and not exactly. The Edge between them keeps a small opening, and one contact Curve crosses the Edge a little before the point where both should meet it. The band ends there with a section of about a micrometre, and the short rest of the Edge stays as it is, with every section alike.

**No proof is left out for a thin section.** An error in the direction of a Face moves a point by that angle times the distance over which it acts. The [contact budget](fillet-curvature.md#contacts-between-stations) takes the shorter of the two lengths of a row of the fit for this distance ℓ, along the Edge and across it, and allows an angle of 3.3·10⁻⁶ mm / ℓ and a curvature of 6.7·10⁻⁶ mm / ℓ². The same bound holds for a thin section as for a wide one. What the other proofs of the fit ask beside such an end is described in [Beside a run-out](fillet-curvature.md#beside-a-run-out).

## How the signed-off rules take the profiles

| Rule | Curvature continuous | Chord width |
|---|---|---|
| The band is closed before it is sewn (the rules of Vertex, Edge and Face) | unchanged: the rim is the spring ball's contact curves | unchanged |
| Chain end, cap points P (the rule of the end of a chain) | unchanged with the spring ball (R) | unchanged with the ball of the place (r solved there) |
| Joint and Proposal G (the rule of the joints of a blend) | unchanged; the gap is measured with R | unchanged with r at the Vertex |
| Runout (the rule of the run-out of a blend) | [Principle 6](#6-the-section-where-the-blend-runs-out), as the conic | `CannotRunOut`: row 13 names "a cross section without a ball", and has to name "a cross section that does not shrink where the supports become tangent" instead |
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
| 7 | the supports become tangent along the Edge | the band ends where one contact Curve meets the Edge; where both do a conic in a [pole](#the-pole), and a curvature-continuous section `Unsupported.RunOut` | `CannotRunOut` |
| 8 | the contact runs off a Face toward a sharp Edge (cliff) | notch | cliff, the ball rolls along the Edge with the contacts w apart |
| 9 | two blends meet at a Vertex | mitre or cap, as for any section | as for the circle |
| 10 | three or more blends at a Vertex | `Unsupported.Vertex` | sphere where the pieces are constant with one radius, else `Unsupported.Vertex` |
| 11 | a change of support across a smooth Edge, an older round rebuilt | compare [one-sided sections and derivatives](fillet-curvature.md#construction-and-boundary-cases) before joining | as the circle |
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
   - The section passed to the operation is `BlendSection::Ball { size: BallSize::Radius(r·q(shape)) or Width(w), curve: BallCurve::Arc, Conic { rho } or Curvature { shape, g3 } }`. The feature converts its sizes to the ball once, in `FilletCrossSection::ball_scale` (q(shape) for the curvature-continuous section by its radius, 1 otherwise): the size of each set, the sizes of its controls, and back for the sizes its markers show. The operation never sees r.
2. **Phase A.** Unchanged: the ball of the place, with R or with r solved from w.
3. **Phase B, folded.**
   - `folded_blend` builds the section at one place: `CurvatureArc::layout` for the curvature-continuous section, the arc for the chord width.
   - It extrudes or sweeps that section as it does the conic.
4. **Phase B, procedural.** The procedural `BlendSurface` evaluates the curve of the section at each station ("Stage 4" below):
   - the arc for the circle and the chord width, the conic of a constant rho, each a profile in the frame of its fitted vectors;
   - a [bounded G2 net](fillet-curvature.md) fitted to the Hermite pieces of Principle 2. The layout determines the reference intervals. Wedge shares only initialize the transverse fit.
   The fit along u gets the rates of the layout by implicit differentiation using its Jacobian.

5. **Phase C.** Unchanged.

### Stages

1. **The refactor of `BlendSection`** (Principle 5), with `is_ball_arc` and `shrinks_where_tangent`.
2. **Chord width:** folded and procedural (the procedural surface knows the arc; its ball is solved per place, "Stage 4").
3. **Curvature continuous, folded:** extrusion and sweep. This opens the old files whose fillets fold.
4. **The procedural surface for every `BallCurve`:** the conic and the curvature-continuous section on supports without symmetry, by one rule ("Stage 4" below): the conic as a profile, built; the curvature-continuous section as a net, designed.

### Stage 4: the procedural surface of every section

**Rule.** The procedural Surface evaluates data fitted along u. A fixed profile is exact in v. A curvature-continuous net bounds the error in both directions. A section whose curve, in the frame of its fitted vectors, is the same curve at every place of the edge is a *profile*: S(u, v) = M(u) + a(v) · X(u) + b(v) · Y(u), with M, X and Y fitted along u from the exact cross sections and (a, b) a planar curve fixed for the whole surface (`SectionProfile`). A section whose curve changes its shape along the edge is a *net*: its control points in v are the fitted data. The frame of a profile is chosen so that the shape of the section in it does not change:

| Section | M | X | Y | profile (a(v), b(v)) | places of the contact points | range of v |
|---|---|---|---|---|---|---|
| circle (the arc of a ball, of a radius or of a width) | the centre of the circle | the radius vector to the shoulder | the radius vector a quarter turn on | (cos v, sin v) | their angles, along u | the turn |
| chord (chamfer) | the middle of the contact points | half the chord, left to right | the unit normal away from the centre, no part of S | (v, 0) | ±1 | ±`CHORD_PLACE_REACH` |
| conic of a constant ρ (of a radius or of a width) | the middle of the contact points | half the chord, left to right | the apex less the middle | (v, w (1 − v²) / 2) / D(v), D(v) = 1 + (w − 1)(1 − v²) / 2 | ±1 | ±(1 + 2δ) |
| curvature continuous | – | – | – | a net (below) | ±1 | the band and its reach |

The conic is the rational quadratic of the folded conic, L = M − X, P1 = M + Y, R = M + X with the weights 1, w, 1 (w = ρ / (1 − ρ)), in the place v = 2t − 1 of its parameter t ∈ [0, 1]: two conics of one ρ are the same curve in the affine frame of their triangle L, P1, R, whatever the angle between the supports, which only changes the frame. Its reach δ in t is that of the folded conic (`ConicArc::reach_of_weight`, a function of w alone), so the range of v is the same at every u. Over a range of v within the reach the profile is one rational quadratic with positive weights, the Bernstein coefficients of D: the patches of the surface are the quintic pieces of the fit in u times that quadratic in v, as the quarter arcs are for the circle.

Consequences:

- **One form.** Every evaluation, bound and search of the surface reads the profile; the closed forms of the circle and of the chord are its special cases (`SectionProfile::values`, `pieces`, `reaches`, `nearest_in`, `least_motion`). On a conic the place of a point of the section at u is the root of a quartic ((S − p) · S_v), the inverse of a point of the section is closed (ξ / (1 + η (1 − w) / w) in the coordinates of the axes), and the least motion of the band along the axis is the least of a ratio of quadratics.
- **What holds only for circles stays with circles.** The tube about the centres, the proof that a round touches its support nowhere else (the points of a round lie on the spheres of its balls, those of a conic do not), the joints of two rounds and the way along the cross sections of an intersection (whose bounds take the bend of a section for its speed, which a conic's curvature is not, `SectionProfile::bend_within_speed`) ask whether the section is a circle, or a circle or a chord, and leave a conic to the general way. A conic gives its contact curves to an intersection with its support as known tangential branches, as a round does.
- **A course of ρ is no profile.** Where ρ varies along the edge the shape of the conic in its frame changes along u. Such a section would be a net, or a profile with its weight as a fourteenth fitted coordinate of every blend surface. Neither is built: a conic whose ρ varies and that does not fold is `Unsupported.Surface`, as a chamfer whose offsets vary is. No file of the earlier application has one (`rhos` occurs in none).
- **A course of r and a width are.** The radius of the ball scales M, X and Y and not the shape. A width has its ball solved per place, then its circle or conic: its radius by Newton on the distance of the contact points around the system of the cross section, which keeps its four unknowns (the width, below).
- **The surface reaches as far as its profile.** The domain of a chord and of a conic in v ends at the range of the profile ([`DomainLimit::NoSection`] beyond), and their contact points lie at the fixed places ±1, so their contact curves on the surface are lines of the parameter plane.

**The width.** The cross section of a width at u is the ball of radius r whose contact points lie w apart: Newton on g(r) = |A(r) − B(r)| − w, each step the solve of the system of the radius r from the unknowns of the step before, g′(r) = ĝ · (A_r − B_r) with the motion of the contact points per radius at fixed u, x_r = −F_x⁻¹ F_r, F_r = (σ_A n_A − σ_B n_B, σ_A n_A · T); it starts from the radius of the planar wedge of the normals at the predicted contact points, w / |σ_A n_A − σ_B n_B| (`BallSize::radius_of_width` in vector form). The rates of the fit come from g′(u) = w′: r′ = (w′ − ĝ · (A_u − B_u)) / (ĝ · (A_r − B_r)); for the plane of a circle, which leans where the radius changes, also r″ from g″(u) = w″, with g″ = ĝ · D″ + (|D′|² − (ĝ · D′)²) / |D| and D″ linear in r″ through x″ = x″₀ + x_r r″.

**The curvature-continuous net.** The [signed-off implementation plan](fillet-curvature.md) specifies the construction, boundary cases, cost and acceptance tests. The reference Curve is the existing folded section at each station, with its parameter normalized to [−1, 1]. Its Hermite intervals have widths 2Lᵢ/T for total layout length T. The fold retains its exact geometry.

The net S(u, v) = Σⱼ Nⱼ(v) · Pⱼ(u) uses a common C2 quintic basis Nⱼ within each deterministic chunk. The initial inner knots are ±(1 − shape)/(1 + shape), with one inner knot at zero for shape 1. Refine the basis to bound the deviation from the reference, holding both spring jets through second order at the stations. Assigning the wedge intervals directly to the reference Hermite pieces can [introduce a second support intersection](fillet-curvature.md#a-second-intersection-on-a-regular-input).

Fit the controls and support parameters along u with their rates. Verify the continued domain, the final Surface and both trimmed contacts over their intervals. The station constraints alone do not establish G2 between stations. Procedural G3 would require fourth support derivatives for the motion of the curvature rate. The available order is three.

**Cases.**

| No. | Case | What the surface does |
|---|---|---|
| 1 | a conic of a constant ρ on supports without symmetry, or across a change of support | the profile surface of the conic |
| 2 | a conic whose ρ varies along the edge, not folded | `Unsupported.Surface` |
| 3 | a circle or a conic of a varying radius | the profile surface |
| 4 | a width, circle or conic | the ball solved per place, the profile surface of its circle or conic |
| 5 | the apex of a conic is not decided at a place (its tangents almost parallel, as `ConicArc::of_ball` decides) | no cross section there: the cross sections end, `TooBig` at the place, as for the fold |
| 6 | a conic or a width where the supports become tangent | a conic by [Principle 6](#6-the-section-where-the-blend-runs-out); a width `CannotRunOut` (phase A, `shrinks_where_tangent`), as for the fold |
| 7 | the fold of a conic or of a width (extrusion, sweep, cylinder, torus) | the special case: equal to the profile surface within the accuracy of the fit, tested against it |
| 8 | G2 on regular Surface supports without symmetry | [bounded net](fillet-curvature.md), currently `Unsupported.Surface` until built |
| 9 | G3 without a fold | `Unsupported.Surface` |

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
| the turn θ against 0 (runout) | angle times lever | as the opening of every blend: `classify(θ · R, tol)` with the tolerance of the Edge | a conic closes in a [pole](#the-pole); a curvature-continuous section `Unsupported.RunOut` |
| \|A − B\| against w | length | Newton to `CORRECTOR_TARGET` | – (converged) |
| the chord width's r against the largest size that fits | length | as `TooBig` for the circle | as for the circle |

### Representation of the surfaces

- **Folded curvature continuous:** an extrusion (`Surface::Extrusion`) or a sweep (`Surface::Sweep`) of the section's C2 quintic (C3 septic) B-spline, which reproduces the old Bézier pieces exactly. The old application placed the inner knots at shares fixed by the shape with multiplicity of the degree (C0 in the parameter); the curve is the same.
- **Folded chord width:** a cylinder or a torus.
- **Procedural:** the `BlendSurface` with the profile of the section (the circle of a radius or a width, the conic of a constant rho), fitted as today; the net of a curvature-continuous section, not built ("Stage 4").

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
| procedural | the march and the fit | the layout, station rates, [two fits and interval checks](fillet-curvature.md#cost-and-exit-criteria) | the same, one more unknown |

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

In `Builder::fillet` (`kernel/crates/fwpart/src/solids.rs`):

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
- **G2 at the springs.** Compare folded and procedural G2 over both contact intervals using the [acceptance criteria](fillet-curvature.md#cost-and-exit-criteria). Check the curvature rate for folded G3. Verify that procedural G3 remains unsupported.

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

## As built

What the build changed against the text above, and why:

- **`BallSize::Touching` is not built.** It belongs to the full round (row 10 of [fwpart-compatibility.md](fwpart-compatibility.md)), which adds it with its rule. Until then `BallSize` is `Radius | Width`.
- **`SizeKind` lives on `FilletFeature`** (`size_kind`, one for all sets, as the file has one), not in a `FilletKind::Sets`, which comes with the full round.
- **One conversion of the size, in the feature.** `FilletCrossSection::ball_scale` turns every size of the feature into the size of the ball: those of the sets, those of the controls of a course, and, divided, the sizes the markers of a course show (Steps, 1). A `BallSize::of_curvature` in pm-geometry would have been a second place, since the controls are sizes of the feature as well.
- **The chord width is resolved in phase A where the blend folds.** `own_section` solves the radius of a constant width once per Edge with `Surface::folded_ball_of_width` (the cut of the fold), and the Edge carries the circle of that radius from then on. A width whose blend does not fold keeps its width, and the procedural surface solves its ball per place ("Stage 4", the width).
- **The procedural width solves its radius around the system of four unknowns.** The table of functions names the radius as an unknown of the system with |A − B|² = w²; the build keeps the system of the cross section as it is for every ball and solves the radius by Newton on |A − B| − w around it, each step a solve of that system ("Stage 4", the width). The rates come from the same implicit function, r′ from g′(u) = w′ and r″ from g″(u) = w″, so the fit of a width carries the derivatives of its radius as a course of r does. One system for every ball keeps every closed form and bound of the four unknowns, which a fifth would have changed for the radius as well.
- **A width keeps its band where the supports become tangent.** Phase A asks where the band of the opening closes before a tangent end; for a width that band is the arc of the ball whose contact points lie that far apart (`BallSize::arc_of_width`), which tends to the width and does not close, so the check reports `CannotRunOut` by row 13 of the rule of the run-out of a blend instead of searching a root of an infinite radius.
- **The Face of a round records its section as given.** The Edge carries the circle its width solved to while the blend builds it (above), and the Face records the width (`Chain::recorded`, [local-face-operations.md](local-face-operations.md#rounds-and-chamfers), what the Body records of a blend), so that Move Face and Draft build it again with its width, its ball solved anew where the operation changes the angle between its supports. Built with step 2 of the rounds of the local operations; before it the Face carried the circle and the round kept its radius. A round of a width is no round of one radius for the questions about older rounds of a later blend (`BlendSection::constant_size` has none for it): a later ball is not stopped at it by its radius, and its mitre with a later round of the same section is capped instead of closed by a sphere, as for a round with a course.
- **The touch of the band and a support is measured to its order.** Where the trace looks for the end of a contact on a support, it asks how far apart a band and a support stay within the tolerance (`Blended::touch_reach`, which replaces `contact_radius`). The circle and the conic touch to the second order (`second_order_reach` of the difference of the curvatures); the curvature-continuous section agrees in the curvature, so the first difference is of the third order (`nth_order_reach(3, …)`, the rate of the curvature), with `g3` of the fourth. The difference of the higher order assumes that the trace of the support is a line or a circle, which the supports of a folded blend are.
- **Beyond the springs** (Principle 2, item 6): a share of the transition, not one width.
- **The springs the page shows** are measured by the kernel with the cross section of the circular blend of the spring ball at the middle of the set's first Edge (`OperationsWorld::ball_contacts`), the larger distance of its two contacts from the Edge, and the angle between the directions into the Faces there. A chord width shows none: the width itself says how far apart the springs lie, and the UI offers the chord width with the circle alone.
- **The markers of a course** report the size as the fillet measures it, and the rho of a conic there (`ControlMarkerView.rho`), so that an empty field of a control shows the value the course takes there ([variables.md](variables.md), "UI").
- **The hint `fillet.curvatureHint`** ends with "Corners where three such rounds meet are not built yet." in place of the old application's sentence on G1 corners, which would promise what `Unsupported.Vertex` refuses.
- **The cost of the curvature-continuous band.** Measured with `pm-testing run --perf --jobs 1` (median of 5): one Edge of a block 6.9 ms against 0.5 ms for the circle, G3 7.8 ms, the rim of a hole 0.4 ms (no ends), the propagated rim of lines and arcs 18.8 ms against 1.4 ms. The walkthrough (`curvature-continuous`) shows where it goes: the first cut of the band with an end face, while the ends are sought, is traced (`ssi.no-closed-form`, 129 points), and the later cuts of the same band with the same faces take the closed form of a plane across an extrusion. The conic band on the same Edge (`edge-of-a-block-rounded-with-a-parabola`) costs alike. Why the closed form declines the first cut is open.
- **The procedural conic** ("Stage 4") is the profile of the folded conic in the frame of its contact points and apex, the same arc as the fold within the accuracy of the fit (`the_procedural_conic_along_the_edge_of_a_box_is_its_extrusion`, `…_about_the_rim_of_a_cylinder_is_its_sweep`). Its part tests, `oblique-rim-of-a-cylinder-rounded-with-a-parabola` and `…-with-a-hyperbola` (rho 0.5 and 0.8 on the rim of a cylinder cut at 45° to its axis), agree with the earlier kernel to 2·10⁻¹¹ of the volume. The four steep conics have a regular rolling ball. Their prescribed sections leave the original cylinder.
- **The fitted G2 band** now runs on [regular supports](fillet-curvature.md#sewing-the-four-loft-edges) with the spring contacts of the requested size law. The [compatibility cases](fillet-curvature.md#compatibility-scope) cover six recorded Surface stops across four distinct feature prefixes. Track Vertex and intersection failures separately.

- **The part tests** (Tests, Part tests) are under `kernel/parts/fillet`, their volumes, areas and centroids checked by hand with the layout solved anew outside the kernel:
  1. `edge-of-a-block-rounded-curvature-continuous` and `…-g3`.
  2. `rim-of-a-hole-rounded-curvature-continuous`.
  3. `rounded-rim-by-propagation-curvature-continuous`: the closed top rim of a rectangle with rounded corners (lines and arcs) in place of the D-shaped chain, which it contains.
  4. `corner-of-a-cube-rounded-curvature-continuous`: `Unsupported.Vertex`.
  5. `edge-of-a-block-rounded-with-a-chord-width`, and `foot-of-a-round-boss-on-a-block-rounded-with-a-chord-width` for a concave Edge (both equal to the circle of radius w/√2).
  6. The boss on an inclined plane needs the procedural chord width: `round-where-two-swept-tori-meet-with-a-chord-width` stands for it, the width √2 between two swept tori whose angle changes along their edge, and `oblique-rim-of-a-cylinder-rounded-with-a-chord-width` the width 4 on the rim of a cylinder cut at 45° to its axis, where the angle runs from 45° to 135°; the second agrees with the earlier kernel to 1.1·10⁻⁸ of the volume.
  7. Not run: the files of the old corpus carry no `located` block, so their fillets are not translated into part tests here; the translation of the profiles is tested on small parts written in the tests of `pm-fwpart`.
- **The corners of three (Open points, 2)** cannot be listed yet: which of the curvature-continuous fillets meet at a corner of three follows from their geometry, which only the part tests of the corpus give. The 21 files with curvature-continuous fillets are: `tests/fixtures/` `chamfer-rim-over-g2-round-215929`, `chamfer-rim-over-g2-round-6mm-215929`, `fillet-chamfer-spring-over-g2-round-220128`, `fillet-g2-fading-along-two-rounds-joint`, `fillet-mitre-at-a-sharp-third-edge-011322`; `tests/real-parts/classa-fillet-g2`; `tests/probe-parts/` `p06-mouse-freeform`, `p10-step-corner`, `findings/shell-crosses-itself-demo-part/part`, `findings/shell-of-g2-rounds-slow/part`; `hard-bugs/` `fillet-larger-than-the-rounds-at-its-ends/report-220353/part`, `fillet-onto-a-conic-round-trace-fails/part-191101`; and the `part.fwpart` of the bug reports `2026-10-14-164500-offset-of-fillet-ugly`, `2026-10-15-051203`, `2026-10-15-051323`, `2026-10-16-000045-defective-surface-compare`, `2026-10-18-111041-shell-on-sphere-section`, `2026-10-19-195652-cannot-extend-surface`, `2026-10-19-201054-extend-surface-c0-knots`, `2026-10-19-211138-fillet-on-surface`, `2026-10-19-213718-cannot-shell`.

## Open points

None. Decided at the sign-off:

1. **"Radius" and the default shape keep the meaning of the old files:** the radius is the middle radius at a right angle, the springs those of the ball r·q(shape), and the default shape is 0.5. That makes the springs a ball's of a known radius. A middle radius held at every angle would be one more way to fix the ball (solved, like the chord width) and can be added by the same rule.
2. **Corners of three curvature-continuous fillets are `Unsupported.Vertex`** until the corner patch of the rule of a blend at a Vertex exists, which then has to take a section that is not a ball's arc. This is a regression against the old application's G1 corners for some of the 31 fillets; the build lists the files, and the design of the corner patch takes the curvature section.
3. **The page offers first what the old application had,** chord width only with the circle. They need no new rule.

## Links to add

- [README.md](../README.md): the fillet in the feature list, curvature continuous and chord width, with a link here.
- [conic-fillet.md](conic-fillet.md), "Open": the procedural surface for non-circular sections is shared with the curvature section, and `rolls_a_ball` splits (Principle 4).
- the rule of the run-out of a blend, row 13: the chord width; the row names the sections that do not shrink where the supports become tangent.
- the rules of Vertex, Edge and Face, the sphere corner: `is_ball_arc`.
