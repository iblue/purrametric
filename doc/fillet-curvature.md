# General curvature-continuous fillet

## Goal and principle

Build the G2 band on regular supports without symmetry, including a radius course and a ball solved from chord width. The spring ball determines the contacts. The layout and the Hermite pieces of [the curvature section](fillet-profiles.md#2-curvature-continuous) determine the Curve at every station. The band must reproduce that Curve within a declared error, meet both supports to second order and retain the intended material. Folding is an exact evaluation of the same construction under a symmetry.

**Signed off by the user on 2026-12-15. The [first milestone](#as-built) is complete. The [fit can reverse direction](#where-the-grid-fails), so integration is on hold.** This document governs the G2 net in [Stage 4](fillet-profiles.md#stage-4-the-procedural-surface-of-every-section). It supersedes the earlier requirement to rebuild the section on wedge intervals with a common speed and to reproduce every section exactly in v. The existing folded construction stays unchanged. The [counterexample](#a-second-intersection-on-a-regular-input) shows why.

## Implementation handoff

Start with [steps 1–3](#work-in-dependency-order). Deliver the regression test, exact station values and rates, and a measured prototype of the transverse fit. Compare the fit with the reference over the band and its usable continuation. Record error bounds, regularity, support crossings, control counts and cost. Proceed to integration when the prototype establishes these properties. If the representation cannot meet them, report the failed invariant and the cost of revising the representation. Keep the existing section geometry and tolerances intact.

| Work | Entry points |
|---|---|
| Reference layout, spring data and transverse fit | [CurvatureArc](../kernel/crates/geometry/src/blend_curvature.rs), [SurfaceDerivatives](../kernel/crates/geometry/src/derivatives.rs), [spline fitting](../kernel/crates/geometry/src/fit.rs) |
| Exact station and longitudinal fit | [section](../kernel/crates/geometric-algorithms/src/blend_build/section.rs), [chunks](../kernel/crates/geometric-algorithms/src/blend_build/chunks.rs) |
| Surface definition, evaluation, inversion and bounds | [BlendSurface](../kernel/crates/geometry/src/blend_surface.rs), [nearest points](../kernel/crates/geometry/src/blend_surface/nearest.rs), [Blended](../kernel/crates/geometry/src/blend.rs) |
| Integration and independent checks | [tracing](../kernel/crates/operations/src/blend/trace.rs), [sewing](../kernel/crates/operations/src/blend/stitch.rs), [continuity analysis](../kernel/crates/analysis/src/continuity.rs) |

## Signed-off decisions

1. **Reference Curve.** Use the existing Hermite pieces with the lengths from the layout. Normalize the parameter by the total layout length T so the springs are at v = ±1. The derivative has length T/2 at each node because the intervals have widths 2Lᵢ/T. Replacing those widths by wedge shares while keeping the speed changes the Hermite control points. For two straight traces the rules agree. On curved supports the lengths can be asymmetric.
2. **Representation.** Use a fixed C2 quintic basis across each deterministic chunk, with a bounded approximation of the original section where its joints move. Keep the spring positions, first derivatives and second derivatives as constraints at the stations. Refine the basis from the residual over the whole section. Wedge shares supply initial knots only. The number of controls follows from the required accuracy. Rescaling each original piece independently to fixed intervals would give unequal one-sided speeds and violate the Surface contract.
3. **Acceptance.** Bound position, normal and second fundamental form errors of the delivered Surface over both contact intervals. An angular error times a lever and a curvature error times half the squared lever both consume length tolerance. Account for the conditioning of the spring tangent and the section tangent as a basis. A positional residual alone cannot establish G2.

**Numerical work still required.** Derive and document the local lever, error budgets and interval bounds in pm-numerics from the local tolerance and resolved lengths in the tangent plane. Include error from both fits. Demonstrate the bounds on the prototype before using them to accept a band. An unresolved interval cannot certify a contact. Preserve the reason and location of failure. The sign-off establishes the construction and acceptance criteria without prescribing numerical constants.

## Construction and boundary cases

A piece can continue only as far as the section and its contact data have the continuity required there. Compare the actual one-sided limits. The ball alone does not determine the section when the curvature of a support changes. This qualifies [the rule for courses](fillet-variable.md#6-where-the-band-is-tangent-across-a-cross-section-and-where-it-creases) and the smooth change of support in case 11 of the profile design. The same issue occurs when a spring crosses a joint inside a Surface.

| Data at a boundary, after orientation and parameter correspondence | Consequence |
|---|---|
| Both limits exist and the sections and the required derivatives agree | Continue the same fit. A periodic seam must also account for winding on the supports. |
| The section agrees, but its derivatives for a single fit do not | End the fit on each side. Share the Curve. Classify smoothness by the tangent planes along it. A crease requires an Edge. |
| The sections disagree | There is no shared Curve. Use an independently established joint or mitre only where its construction applies. Otherwise report the unsupported join at its source. |
| A required limit cannot be resolved | Report the missing data or failed solve at the support and station. Never average across the boundary. |

Locate crossings of reported support joints along the spring PCurves, including contacts along a joint and the ends of spans. A second derivative jump can change the section itself. A third derivative jump can change its motion even where the section agrees. Use derivatives from the retained side. A positive width alone does not establish transversality. Require a regular Surface at each spring and a resolved independent direction across it.

| Construction | Result |
|---|---|
| Symmetry and regular continuation | Existing exact extrusion or sweep, including folded G3. Compare forced procedural G2 against it. |
| Regular G2 between two Surface supports | Net for constant or varying radius or width. Keep the existing feature conversion and solver frames. |
| No admissible layout at a station | Existing no-section limit and localized `TooBig` where the band requires it. Distinguish a failed numerical certificate from geometric infeasibility. |
| Continuation requested outside the regular domain | Bound the domain by verified reach. Distinguish missing chunk data from a genuine limit of the section. |
| Tangent runout, cliff, or corner requiring a patch | Keep runout refusal, the notch construction and unsupported corner respectively. No ball-arc shortcuts. |
| Procedural G3 | Keep `Unsupported.Surface`. The current rate-based fit would need fourth support derivatives for the motion of the curvature rate. The public derivative order is three. |

## Work in dependency order

1. **Establish the references.** Turn the counterexample below into a section test. Check both orientations, scale and reflection. Include a plane pair, an asymmetric circular trace against a plane, a sweep, an oblique rim and a changing free-form support. Record the original geometry, spring locations, areas, volumes and downstream references. Recheck the available reproducers from the fillet audit on the implementation baseline. The audit identified understated same-parameter deviations and temporary Edges left behind when one side of a cut was discarded. Prioritize the shared PCurve error contract and cut ownership before enabling new production paths. Keep round scheduling and region selection separate.
2. **Build one exact station.** Reuse `SectionSolution`, support frames, `CurvatureArc::layout` and the existing width solve. Sign normal curvature toward the ball and orient both tangents with increasing v. Extend `SurfaceDerivatives` to differentiate that curvature along the moving spring with its rotating tangent. The geodesic rate returned by `normal_curvature_rate` is a different derivative. Factor the layout equations and Jacobian once, solve J x′ = −Fᵤ for x = (L₀, L₁, κ), and propagate the frame, lengths and moving breaks at fixed normalized v. Check rates by independent differences on smooth spans, including reversed traversal. Keep shape 1 and the existing sliver rule in the reference layout.
3. **Prove the representation before integrating it.** Start with the wedge knots as a basis. Reuse the held controls of `SplineData::least_squares` for the spring jets and a common linear fit for positions and their rates on a fixed grid. Compare the candidate and reference after subdividing both at the union of their breaks. The largest norm of the Bernstein difference coefficients bounds the positional residual on each interval. Bound derivatives with the corresponding derivative polynomials. Check regularity, the side of departure and additional intersections separately. Include the continued polynomials beyond the springs and establish a common usable reach. Stop the prototype if the accuracy, reach or cost cannot be established.
4. **Fit along u.** Share the march, refinement, coarsening and periodic closure in `blend_build`. Keep the existing profile storage for circles, chamfers and conics. Fit the control vectors and both support UV pairs on shared nodes. Choose refinement from the definition and the chunk, independent of the requested window. Represent a preceding boundary and its first two derivatives exactly by knot insertion into a common refinement at a join. Extension must preserve previous data. Verify the total error after coarsening. A bound for all v at one station gives no bound between stations in u.
5. **Make the net a complete Surface.** Use the actual biquintic patches for derivatives, normals, boxes, cones, singularities, motion, inversion, nearest points, placement and intersections. Fitting world-space controls independently can destroy exact planarity between stations. Use a section plane only as a search seed unless its invariant is established. Verify roots and forward motion on the returned Surface. Preserve the existing domain limits, seams, support frame conversion and contact lines at ±1. Keep profile-specific tube and sphere proofs restricted to their domains.
6. **Certify the delivered contacts and the Body.** Bound same-parameter separation of each returned Curve and both PCurve images over their full interval. Compare oriented normals and the second fundamental forms on a common tangent basis, including the mixed term, using subdivision and derivative enclosures. The exact G2 argument uses equality of the whole spring Curve and its normal field. A fitted net does not inherit those identities. Check position, tangent, curvature and regularity again on the final trimmed intervals. Use `pm-analysis` continuity samples as independent witnesses. Separate approximation failure from a missing layout in error propagation.
7. **Trace and sew.** Replace the reference-section estimate in `TracedPiece::touch_reach` for contact decisions with a bound over the relevant side and interval. The leading separation for G2 depends on the difference of the two curvature rates across the spring. Where that difference vanishes or is unresolved, bound the actual gap. A search reach alone cannot establish contact. Carry known spring branches through intersection, check for other crossings, and verify retained Loops and cut descendants in both participant orders. Preserve names and lineage. Do not introduce retries for this profile.

### Measuring one transverse basis

The prototype uses a common fixed grid for every station in a test. It measures the error at the *same* normalized place. On a reference piece with local parameter t, its rate at fixed v is the rate of the Hermite polynomial at fixed t plus its quartic derivative times the affine rate of t. This gives another quintic. Each least-squares problem therefore uses the same matrix, including the same held indices, for the position and its rate. A moving knot can lower the continuity of the rate to C1. Measure the error of the rate separately.

The spring jets constrain the three outer controls on each side. The continued end polynomial is part of the prescribed Curve. Holding the controls active on an entire end span fixes that polynomial by its blossom, including its continuation. This requires an end span inside the first transition of every station on that side. Bisect the outer wedge spans until this holds and the two sets of controls are disjoint. The remaining grid is common. Refine spans where the Bernstein residual over a reference overlap exceeds half of `FIT_ACCURACY`. The two position fits have equal shares by the triangle inequality. Leave the remainder of `LINEAR_RESOLUTION` for modelling and numerical errors. Record the derivative bounds on the same overlaps and verify the end constraints on each side. A bound on the transverse fit alone cannot certify the eventual Surface.

For a spatial displacement along the support at a spring, take the shorter resolved length along the two independent directions as the local lever ℓ. For a unit change of normalized section parameter the transverse length is T/2. For a longitudinal interval of width h the longitudinal length at the station is h times the spring speed. Resolve the two tangent directions before converting parameter derivatives to physical units. If their unit vectors have dot product c, the inverse metric in this scaled basis has norm 1/(1 − |c|). An error in the first derivatives is amplified by its square root, an error in the second form by the full norm. Equal shares of the contact tolerance for position, angle times ℓ and curvature times ℓ²/2 give the three contact budgets. Both fits must be accounted for in each share. The test compares derivatives at the springs. Certification along u requires bounds on speed, the inverse metric and both fits over the whole interval.

## Cost and exit criteria

This is a geometry and intersection change across pm-geometry, pm-geometric-algorithms and pm-operations. The main cost uncertainty is the refinement needed to represent moving joints and certify the contact intervals. The first implementation milestone ends with a measured comparison of the representation on exact stations, before changing the operation.

For m controls across and n quintic spans along, the fitted data take O(mn) space. A section coefficient with two UV pairs occupies 8(3m + 4) bytes before metadata, 320 bytes at m = 12 against 104 for the present profile. The 12 and 9 controls of Stage 4 are starting sizes for three and two pieces. Refinement can increase them. Each station adds a three-variable layout and one linear solve for its rate. Fixed-degree banded least squares is linear in controls plus samples with fixed constraints. Patch count before further subdivision is n times the number of transverse spans. Measure peak controls, allocation, spans, subdivisions, time and memory. Keep ordinary profiles at their existing storage cost and keep evaluation allocation-free.

Compare shape 0.1, interior shapes, the limit approaching 1 and shape 1. Include periodic seams, changed support frames, radius and width courses, extensions in different orders, poor transversality and a failed layout. Check both spring Curves, forward motion, support side, topology, area, volume, centroid and subsequent edits. Repeat with reversed selections, trace on and off, and nearby sizes. Run the kernel gate and the [file-by-file compatibility comparison](fwpart-compatibility.md) against the current baseline before landing.

## Evidence

### A second intersection on a regular input

Independent numerical reconstruction of the curved-support test in [the section tests](../kernel/crates/geometry/src/blend_curvature.rs#L1316). The ball centre is (0, 0), its radius is 1 mm and the contacts are (1, 0) and (0, 1). The first trace is a circle of radius 3 mm centred at (−2, 0), the second is the line y = 1. The turn is π/2, shape is 0.3 and G3 is off.

Solving the layout gives (L₀, Lₘ, L₁) ≈ (0.40846388, 0.93530677, 0.27741164) mm and κ ≈ 1.17561153/mm. The wedge shares with common speed instead give Hermite speed factors (0.37411899, 0.87294431, 0.37411899) mm on the three unit intervals. For the last transition let t run from 0 at the plane spring to 1 at its joint. The signed distance y − 1 in mm, rounded for display, is

```text
current      t³ (−0.0149932248 − 0.0002279467 t + 0.0001711536 t²)
superseded   t³ (+0.0112605767 − 0.0370358388 t + 0.0107252442 t²)
```

The current factor stays negative. The superseded one changes sign, with a second root near t = 0.336918. Its excursion on the opposite side reaches 0.00004175 mm, over four times the kernel linear resolution. Both polynomials match position, tangent and curvature at t = 0. This is a geometric change before any fit along u. Integration with 16 and 32 Gauss–Legendre nodes agreed at the precision shown. This calculation tests the superseded formula independently of any procedural implementation.

### Compatibility scope

The diagnosis and triage for `0144c1e50` record six curvature stops at unsupported Surfaces across four distinct feature prefixes. All six cached inputs request G2. Keep every file as an acceptance case.

| Feature | Files | What to check |
|---|---|---|
| F37 | `195652-cannot-extend-surface`, `201054-extend-surface-c0-knots` | Four Edges of a loft, then downstream references |
| F4 | `classa-fillet-g2`, `shell-crosses-itself-demo-part` | A run after an earlier G2 round, then later fillets |
| F5 | `p06-mouse-freeform` | Free-form history and a preceding round |
| F3 | `p10-step-corner` | Three selected Edges. Check the corner separately. |

Three other files stop at unsupported Vertices and one at intersection. The six Surface stops measure exposure to the missing capability. They do not predict six complete translations.

## As built

1. **References.** The counterexample is the section test `a_section_between_a_curved_trace_and_a_line_meets_each_only_at_its_spring` in `pm-geometry` (`blend_curvature`): the layout in both orientations, scaled, moved and mirrored, the side functions of both traces on the Bernstein coefficients of every piece, and the second crossing of the wedge shares. `a_section_between_a_curved_trace_and_a_line_takes_off_the_area_the_earlier_kernel_takes_off` compares the area the section takes off the corner, by Green's theorem over its pieces, with the earlier kernel's loss on the same corner extruded: within 10⁻⁷. The fillet radius of the earlier files names the middle arc at a right angle, so its ball is r · q(shape); the corner needs the radius 3 / q(shape) for the ball of radius 3. Part tests: `corner-of-an-extruded-circular-segment-rounded-curvature-continuous` (the asymmetric circular trace against a plane, built by the existing extrusion and checked by hand to 10⁻¹⁰), `oblique-rim-of-a-cylinder-rounded-curvature-continuous` and `top-rim-of-an-extruded-spline-arch-rounded-curvature-continuous` (both `Unsupported.Surface`, with the earlier kernel's volumes as the targets of the net). The plane pair and the sweep are `edge-of-a-block-` and `rim-of-a-hole-rounded-curvature-continuous`. The audit's reproducers fail on the baseline as it describes: 00610229 at 1.7, 2.0, 2.4 and 2.499975 mm and with its three targets at 2 mm, 00537991 at 11.7, 12.0 and 12.7 mm, all `Internal.Check`.
2. **One exact station.** `SurfaceDerivatives::normal_curvature_motion` differentiates the normal curvature along a moving point with a direction that turns; `normal_curvature_rate` is its geodesic case. The layout equations and their Jacobian live in one place, `LayoutSystem`, which Newton and the rate both use; it also gives the derivatives of the equations by the springs, the turn and the curvatures of the traces. `CurvatureArc::rate` solves J x′ = −Fᵤ and propagates the plane, the joints, their headings and the length of the middle; `CurvatureArc::point_normalized_rate` gives the rate of the point at a fixed normalized place, moving breaks included. `CurvatureStation::at` builds the station from a solution of the ball between two Surfaces. For the trace use the true inward support normal n and the section plane normal z. The tangent is the unit vector along n × z. Differentiate both normals and the normalization. An approximate ball solve can leave the direction perpendicular to its radius outside the support tangent plane by more than the resolution of the tangent inversion. This construction keeps that inversion on the support. The independent contact check still sees the entire residual of the ball solve. The rates agree with central differences of layouts (shapes 0.3, 0.7 and 1, nine places including beyond the springs) and of marched stations on the oblique rim (shapes 0.3, 0.5 and 1, five places along the edge), in both directions and from either spring. With shape 1 the one joint is reached from opposite springs in the two orders, which agree within the Newton target of 10⁻⁸ mm.
3. **Transverse prototype.** The [tests](../kernel/crates/geometric-algorithms/src/blend_build/curvature_tests/transverse.rs) evaluate the reference and the fitted section, including the continuation of both ends. Run `cargo test -p pm-geometric-algorithms --lib curvature_tests::transverse -- --nocapture --test-threads=1` from the kernel directory. The operation still uses the established folded paths and reports `Unsupported.Surface` where it needs the general G2 Surface.

### What the station tests establish

The fit starts with the wedge grid and bisects the outer spans to hold all six active controls on each end. It samples four midpoints per span and fits position and motion separately on that common basis. For every overlap, differentiate each polynomial before restricting it to the common interval. Differentiating a difference on an arbitrarily short overlap would amplify roundoff. Check the largest residual coefficient for each derivative as well as position. Positive dot products between all pairs of transverse derivative controls certify forward motion relative to the reference on the overlap.

For each reference and candidate piece, take the normal at its midpoint. Positive projection of every product Sᵤ × Sᵥ of derivative controls on that normal proves regularity throughout the piece at this station. For the plane and cylinder, bound the signed plane distance and (r² − R²)/(2R) by Bernstein coefficients, with r the radial distance and R the cylinder radius. At the spring, check the three held coefficients against the ball corrector target. The remaining coefficients establish the side of departure, with the opposite sign on the continuation. This checks for extra crossings to the accuracy of the spring solve. The test compares position, tangent plane, mixed and transverse second form entries against the support using the lever and inverse metric above. The longitudinal second derivative and any bounds between stations require the fit along u.

### Measurements on the oblique rim

A constant radius of 1.5 mm traverses a full turn. Linear radius and chord width courses from 1 to 1.5 mm traverse a half turn. Each row covers 17 stations including both endpoints. Reach gives the common extension past each spring in normalized v, rounded down. The error columns give upper bounds rounded up, in mm per corresponding power of v or u. The bound on Sᵤ measures the fit of the motion at fixed v. It has no positional tolerance of its own.

| Ball | Shape | Passes | Spans | Controls | Reach A / B | Position | Sᵥ | Sᵥᵥ | Sᵤ |
|---|---:|---:|---:|---:|---|---:|---:|---:|---:|
| Constant | 0.1 | 3 | 9 | 30 | 0.090 / 0.088 | 3.41e−7 | 7.04e−5 | 0.0211 | 4.01e−7 |
| Constant | 0.3 | 4 | 20 | 63 | 0.230 / 0.225 | 4.07e−7 | 1.21e−4 | 0.0282 | 4.79e−7 |
| Constant | 0.5 | 5 | 23 | 72 | 0.333 / 0.326 | 2.92e−7 | 7.30e−5 | 0.0143 | 8.09e−7 |
| Constant | 0.9 | 4 | 17 | 54 | 0.473 / 0.465 | 4.56e−7 | 1.12e−4 | 0.0541 | 1.16e−6 |
| Constant | 0.99 | 5 | 10 | 33 | 0.497 / 0.488 | 7.73e−8 | 2.56e−5 | 0.0221 | 2.86e−7 |
| Constant | 1 | 5 | 19 | 60 | 0.499 / 0.491 | 1.91e−7 | 6.25e−5 | 0.0179 | 1.05e−6 |
| Radius course | 0.3 | 4 | 19 | 60 | 0.230 / 0.226 | 2.88e−7 | 8.38e−5 | 0.0199 | 4.11e−7 |
| Radius course | 1 | 5 | 19 | 60 | 0.500 / 0.492 | 1.91e−7 | 5.94e−5 | 0.0165 | 8.42e−7 |
| Width course | 0.3 | 3 | 13 | 42 | 0.230 / 0.228 | 3.90e−7 | 6.68e−5 | 0.00812 | 6.01e−7 |
| Width course | 1 | 5 | 16 | 51 | 0.499 / 0.495 | 7.74e−8 | 2.49e−5 | 0.00675 | 1.92e−7 |

All rows passed the station checks including regularity, forward motion and support side throughout both continuations. The translated asymmetric section at shape 0.3 also passed in both orders with 23 spans, at most 3.19 × 10⁻⁷ mm position error, at most 1.54 × 10⁻¹⁴ error in the unit translation rate, and reach of at least 0.251 on the cylinder and 0.171 on the plane.

In the optimized test profile on an AMD Ryzen 7 5800X with other builds active, the median of five serial runs per row ranged from 3.6 to 16.9 ms for 17 stations. The largest grid above took 11.9 ms at the median. The timer includes forming the reference polynomials, fitting both fields and bounding their residuals, including the orientation check. It excludes the ball solve, station construction and independent checks of regularity, support side and contact. These are measurements of one stage only.

For s spans the grid has 3s + 3 controls. The measured rim grids would cost 752 to 1,760 bytes per stored row including support parameters. Temporary storage is much larger. Counting allocations around the fit alone in a single-threaded diagnostic build gave 7,252 to 22,645 allocation or reallocation requests per row of this table, with 3.20 to 10.01 MB requested cumulatively and up to 888,807 bytes live above the starting level. The prototype retains the extracted position and velocity pieces for every station for independent checks. Each pair takes 1,472 bytes. A production fit would need to reuse the banded solve workspace and stream the checks.

### Measurements on the six files

A diagnostic build intercepted the first unsupported G2 Edge of each file. It solved the same ball with the arc profile solely to obtain contact data, keeping the original size, supports, interval, start and continuation. The G2 station and transverse fit then used the original shape. All 17 stations per file passed the available spring checks and the tangent plane regularity test over the fitted band. The two pairs of files sharing a feature prefix gave the same results.

| First stop | Shape | Spans | Controls | Reach A / B | Position bound in mm | Lower bound on normalized cross product projection |
|---|---:|---:|---:|---|---:|---:|
| F37, both lofts | 0.5 | 36 | 111 | 0.333 / 0.333 | 1.11e−7 | 0.995 |
| F4, both second rounds | 0.6 | 5 | 18 | 0.374 / 0.374 | 1.03e−12 | 0.951 |
| F5, mouse | 0.5 | 26 | 81 | 0.285 / 0.361 | 1.52e−7 | 0.998 |
| F3, step corner | 0.5 | 5 | 18 | 0.333 / 0.333 | 8.88e−13 | 0.923 |

The diagnostic did not check other support crossings on these general Surfaces, the remaining Edges or any later features. The uninstrumented translator gave the same file-by-file outcomes as `c326e39c0` on the 639 corpus entries and 153 download entries. Of the 498 parts built by the earlier kernel, 391 matched and one agreed with the independent check that disproves the earlier result. One additional download was unavailable in both runs.

### Where the grid fails

Use the translated asymmetric section above with a unit ball and a circle of radius 3. At shape 1 − 10⁻¹⁰ the two initial wedge knots sit near ±5 × 10⁻¹¹. The actual middle lies near v = 0.203416 and has width 1.118 × 10⁻¹⁰. The fit has 14 spans and bounds the position error by 4.64 × 10⁻⁷ mm. Nevertheless, halfway from zero to the positive wedge knot, the scalar product of the fitted and reference tangents is about −0.209 mm². The corresponding normals of the translated sections therefore also point to opposite sides. The error in position there is less than 2 × 10⁻¹² mm. A negative product is a witness against forward motion. It does not by itself prove a singularity or a self-intersection.

There are two distinct effects. Near zero, a small displacement between fitted controls produces a large change of derivative when divided by the narrow knot interval. In a separate measurement using a single central knot for all shapes, the observed backward motion there disappeared. At the actual middle, the layout closes the two transitions to the tolerance of the layout solve. Here the nominal middle length is 9.239 × 10⁻¹¹ mm. Its two endpoints are 1.515 × 10⁻⁹ mm apart, a chord 16.4 times that length. Normalizing the Hermite piece by that length magnifies the residual in the derivative. The first and second derivative error bounds were still about 68 and 2.43 × 10¹² mm per respective power of v in the single-knot measurement. At shape 1 − 10⁻¹² the length rule has dropped the middle, while the two distinct initial wedge knots violate the minimum knot separation. At shape 1 the initial knots coincide exactly and the test succeeds.

**Decision needed before integration.** The layout currently drops a middle by relative length, the basis requires distinct knots to be separated by parameter resolution, and refinement is driven by positional error. These three tests leave the orientation of short spans undecided. Use one criterion for the next prototype. Accept a partition only when every overlap, including the continuation, admits a bound for position and forward motion relative to a resolved reference. Make the grid independent of unresolved wedge separations. Bound the closure residual relative to the speed and length of the reference piece before evaluating its derivatives. Report an unresolved station when the reference itself cannot support the bound. A cutoff in shape would depend on the layout, scale and support curvatures.

The revision touches the layout error estimate, the shared partition and the derivative certificate. It must compare the result against the existing folded geometry in both directions. Each additional C2 quintic span costs three controls, 72 bytes per stored row and one patch per longitudinal span. An extra refinement pass requires another banded solve for position and rate per station and one check per overlap, linear in the grid size at fixed degree. The number of passes near a vanishing middle is still open. The prototype leaves the reference section and its tolerances intact.
