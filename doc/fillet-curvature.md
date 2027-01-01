# General curvature-continuous fillet

## Goal and principle

Build the G2 band on regular supports without symmetry, including a radius course and a ball solved from chord width. The spring ball determines the contacts. The layout and the Hermite pieces of [the curvature section](fillet-profiles.md#2-curvature-continuous) determine the Curve at every station. The band must reproduce that Curve within a declared error, meet both supports to second order and retain the intended material. Folding is an exact evaluation of the same construction under a symmetry.

**Signed off by the user on 2026-12-15. The [first milestone](#as-built) is complete. The [transverse fit](#the-transverse-projection-in-the-geometry-layer) now checks [forward motion](#motion-on-the-overlap) in the geometry layer. The [longitudinal fit](#interpolating-the-strip-and-its-two-pcurves) now shares one factorization across the net. The [adaptive fitter](#a-strip-on-the-solver-supports) shares refinement with ordinary profiles and checks both contacts over complete fitted spans. The [inverse check](#inversion-over-the-fitted-pieces) covers the complete fitted strip. [Extensions](#extending-a-fitted-strip) preserve the old boundary through second order. The [moving reference](#a-moving-reference-over-the-whole-strip) now covers the entire oblique rim. The [full offset equations](#moving-sections-on-two-polynomial-supports) now work with [the original smooth supports](#smooth-support-enclosures-on-the-original-geometry), including two curved loft walls. [Moving checks on all 25 general Edges](#moving-checks-across-the-six-files) pass on the measured charts. The fitted Surface now participates in [end cuts and sewing](#sewing-the-four-loft-edges) on the original supports. [The contact lever](#tangency-and-the-length-used-for-comparison) still makes smoothness depend on the fit. Verification on arbitrary supports remains open.** This document governs the G2 net in [Stage 4](fillet-profiles.md#stage-4-the-procedural-surface-of-every-section). It supersedes the earlier requirement to rebuild the section on wedge intervals with a common speed and to reproduce every section exactly in v. The existing folded construction stays unchanged. The [counterexample](#a-second-intersection-on-a-regular-input) shows why.

## Implementation handoff

Start with [steps 1–3](#work-in-dependency-order). Deliver the regression test, exact station values and rates, and a measured prototype of the transverse fit. Compare the fit with the reference over the band and its usable continuation. Record error bounds, regularity, support crossings, control counts and cost. Proceed to integration when the prototype establishes these properties. If the representation cannot meet them, report the failed invariant and the cost of revising the representation. Keep the existing section geometry and tolerances intact.

| Work | Entry points |
|---|---|
| Reference layout, spring data and transverse fit | [CurvatureArc](../kernel/crates/geometry/src/blend_curvature.rs), [SurfaceDerivatives](../kernel/crates/geometry/src/derivatives.rs), [CurvatureFit](../kernel/crates/geometry/src/blend_curvature/projection.rs), [spline fitting](../kernel/crates/geometry/src/fit.rs) |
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
| End where one contact Curve meets the Edge while the Faces still open | The net ends in the section solved there, however thin it is ([beside a run-out](#beside-a-run-out)). |
| Run-out in a point where the Faces are tangent | Close the band in the point with one [closing row](#the-closing-row). |
| Cliff, or corner requiring a patch | Keep the notch construction and the unsupported corner respectively. No ball-arc shortcuts. |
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

Independent numerical reconstruction of the curved-support test in [the section tests](../kernel/crates/geometry/src/blend_curvature.rs#L1396). The ball centre is (0, 0), its radius is 1 mm and the contacts are (1, 0) and (0, 1). The first trace is a circle of radius 3 mm centred at (−2, 0), the second is the line y = 1. The turn is π/2, shape is 0.3 and G3 is off.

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

1. **References.** The counterexample is the section test `a_section_between_a_curved_trace_and_a_line_meets_each_only_at_its_spring` in `pm-geometry` (`blend_curvature`): the layout in both orientations, scaled, moved and mirrored, the side functions of both traces on the Bernstein coefficients of every piece, and the second crossing of the wedge shares. `a_section_between_a_curved_trace_and_a_line_takes_off_the_area_the_earlier_kernel_takes_off` compares the area the section takes off the corner, by Green's theorem over its pieces, with the earlier kernel's loss on the same corner extruded: within 10⁻⁷. The fillet radius of the earlier files names the middle arc at a right angle, so its ball is r · q(shape); the corner needs the radius 3 / q(shape) for the ball of radius 3. Part tests: `corner-of-an-extruded-circular-segment-rounded-curvature-continuous` (the asymmetric circular trace against a plane, built by the existing extrusion and checked by hand to 10⁻¹⁰), `oblique-rim-of-a-cylinder-rounded-curvature-continuous` and `top-rim-of-an-extruded-spline-arch-rounded-curvature-continuous` (both [built and checked against independent values](#two-repository-parts)). The plane pair and the sweep are `edge-of-a-block-` and `rim-of-a-hole-rounded-curvature-continuous`. The audit's reproducers fail on the baseline as it describes: 00610229 at 1.7, 2.0, 2.4 and 2.499975 mm and with its three targets at 2 mm, 00537991 at 11.7, 12.0 and 12.7 mm, all `Internal.Check`.
2. **One exact station.** `SurfaceDerivatives::normal_curvature_motion` differentiates the normal curvature along a moving point with a direction that turns; `normal_curvature_rate` is its geodesic case. The layout equations and their Jacobian live in one place, `LayoutSystem`, which Newton and the rate both use; it also gives the derivatives of the equations by the springs, the turn and the curvatures of the traces. `CurvatureArc::rate` solves J x′ = −Fᵤ and propagates the plane, the joints, their headings and the length of the middle; `CurvatureArc::point_normalized_rate` gives the rate of the point at a fixed normalized place, moving breaks included. `CurvatureStation::at` builds the station from a solution of the ball between two Surfaces. For the trace use the true inward support normal n and the section plane normal z. The tangent is the unit vector along n × z. Differentiate both normals and the normalization. An approximate ball solve can leave the direction perpendicular to its radius outside the support tangent plane by more than the resolution of the tangent inversion. This construction keeps that inversion on the support. The independent contact check still sees the entire residual of the ball solve. The rates agree with central differences of layouts (shapes 0.3, 0.7 and 1, nine places including beyond the springs) and of marched stations on the oblique rim (shapes 0.3, 0.5 and 1, five places along the edge), in both directions and from either spring. With shape 1 the one joint is reached from opposite springs in the two orders, which agree within the Newton target of 10⁻⁸ mm.
3. **Transverse prototype.** The [tests](../kernel/crates/geometric-algorithms/src/blend_build/curvature_tests/transverse.rs) evaluate the reference and the fitted section, including the continuation of both ends. Run `cargo test -p pm-geometric-algorithms --lib curvature_tests::transverse -- --nocapture --test-threads=1` from the kernel directory. The operation still uses the established folded paths and reports `Unsupported.Surface` where it needs the general G2 Surface.

### What the station tests establish

The fit starts with the wedge grid and bisects the outer spans to hold all six active controls on each end. It samples four midpoints per span and fits position and motion separately on that common basis. For every overlap, differentiate each polynomial before restricting it to the common interval. Differentiating a difference on an arbitrarily short overlap would amplify roundoff. Check the largest residual coefficient for each derivative as well as position. Positive dot products between all pairs of transverse derivative controls certify forward motion relative to the reference on the overlap.

For each reference and candidate piece, take the normal at its midpoint. Positive projection of every product Sᵤ × Sᵥ of derivative controls on that normal proves regularity throughout the piece at this station. For the plane and cylinder, bound the signed plane distance and (r² − R²)/(2R) by Bernstein coefficients, with r the radial distance and R the cylinder radius. At the spring, check the three held coefficients against the ball corrector target. The remaining coefficients establish the side of departure, with the opposite sign on the continuation. This checks for extra crossings to the accuracy of the spring solve. The test compares position, tangent plane, mixed and transverse second form entries against the support using the lever and inverse metric above. The longitudinal second derivative and any bounds between stations require the fit along u.

### Two repository parts

The [oblique cylinder](../kernel/parts/fillet/oblique-rim-of-a-cylinder-rounded-curvature-continuous.test.toml) and the [extruded spline arch](../kernel/parts/fillet/top-rim-of-an-extruded-spline-arch-rounded-curvature-continuous.test.toml) both used to stop at `Unsupported.Surface`. Both now produce one solid Shell with the requested G2 band. The tests keep the measures from the earlier kernel as independent targets. The snapshots record the actual output.

| Part | Reference volume in mm³ | Measured volume in mm³ | Reference area in mm² | Measured area in mm² |
|---|---:|---:|---:|---:|
| Cylinder | 250628.98472813 | 250628.98487697 | 27743.14555927 | 27743.14556869 |
| Arch | 13800.22893704 | 13800.22893703 | 3642.14046712 | 3642.14046709 |

The periodic band adds one Face and a second closed contact without a Vertex. The arch tests open ends and the joined continuations. The largest displacement of a centroid coordinate is below 6.7 × 10⁻⁸ mm. These integral checks complement the local checks on the contact Curves and the side of each support.

[Transferring the bounds between trials](#fitting-against-the-moving-reference) preserved every measured property of both solids. On the cylinder the number of section solves dropped from 6469 to 3749 and the number of Newton steps from 133881 to 98579. On the arch these counts dropped from 1022 to 812 and from 35458 to 32744.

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
| Radius course | 0.3 | 5 | 24 | 75 | 0.230 / 0.226 | 3.98e−7 | 6.84e−5 | 0.0109 | 5.26e−7 |
| Radius course | 1 | 5 | 19 | 60 | 0.499 / 0.492 | 1.91e−7 | 5.94e−5 | 0.0165 | 8.42e−7 |
| Width course | 0.3 | 5 | 23 | 72 | 0.230 / 0.227 | 3.08e−7 | 5.30e−5 | 0.00841 | 2.91e−7 |
| Width course | 1 | 5 | 17 | 54 | 0.499 / 0.494 | 1.13e−7 | 3.58e−5 | 0.00961 | 3.19e−7 |

All rows passed the station checks including regularity, forward motion and support side throughout both continuations. The translated asymmetric section at shape 0.3 also passed in both orders with 23 spans, at most 3.19 × 10⁻⁷ mm position error, at most 1.54 × 10⁻¹⁴ error in the unit translation rate, and reach of at least 0.251 on the cylinder and 0.171 on the plane.

Before the correction of the [width course](#the-same-course-by-radius-and-by-width), in the optimized test profile on an AMD Ryzen 7 5800X with other builds active, the median of five serial runs per row ranged from 3.6 to 16.9 ms for 17 stations. The largest grid in that run took 11.9 ms at the median. The timer includes forming the reference polynomials, fitting both fields and bounding their residuals, including the orientation check. It excludes the ball solve, station construction and independent checks of regularity, support side and contact. These are measurements of one stage only.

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

**Requirement for the prototype.** The layout drops a middle by relative length, the basis requires distinct knots to be separated by parameter resolution, and refinement is driven by positional error. These three tests leave the orientation of short spans undecided. Use one criterion for the next prototype. Accept a partition only when every overlap, including the continuation, admits a bound for position and forward motion relative to a resolved reference. Make the grid independent of unresolved wedge separations. Bound the closure residual relative to the speed and length of the reference piece before evaluating its derivatives. Report an unresolved station when the reference itself cannot support the bound. A cutoff in shape would depend on the layout, scale and support curvatures.

The revision touches the layout error estimate, the shared partition and the derivative certificate. It must compare the result against the existing folded geometry in both directions. Each additional C2 quintic span costs three controls, 72 bytes per stored row and one patch per longitudinal span. An extra refinement pass requires another banded solve for position and rate per station and one check per overlap, linear in the grid size at fixed degree. The number of passes near a vanishing middle is still open. The prototype leaves the reference section and its tolerances intact.

### Motion on the overlap

The closure equations are dimensionless. The layout now solves them to the tighter of the spatial target divided by section scale and the parameter resolution. Each control difference of a retained middle is projected onto its middle heading with outward rounding. A strictly positive lower bound proves forward motion there, since the derivative is a positive multiple of a convex combination of those differences. Work in the section plane before dividing by the short span. An unresolved sign rejects the layout. The test takes one pass over the degree and fixed stack space.

For a separate sweep, take the second support straight. Combine eight turns from 0.01 to 3 rad, five ball radii from 0.01 to 10000 mm, six products of first curvature and radius from −0.5 to 0.9 and 17 gaps to shape 1 from zero to 10⁸ times parameter resolution. Check the original and revised layouts for the same 4080 inputs and compare the middle tangents at the start and midpoint.

| Layout | Middle kept | Merged | Unresolved | Negative midpoint product among those kept |
|---|---:|---:|---:|---:|
| Original | 2651 | 798 | 631 | 133 |
| Revised | 2710 | 798 | 572 | 0 |

All previously resolved inputs still gave a layout. The 572 unresolved inputs include small radii and small turns. The experiment neither certifies those refusals nor tests the longitudinal fit.

The transverse prototype starts with a central knot and two end spans sized by successive halving to lie within the transitions of every station. It no longer needs to represent a middle by two knots at the wedge shares. For each overlap, form derivative controls on the original spans, then evaluate the blossoms on exactly the same interval, including continuations. All arithmetic for these bounds rounds outwards. Bound the difference by the largest norm of corresponding control differences. The smallest lower bound of the dot products of all pairs of tangent controls must be positive. The tangent product belongs to the convex hull of these products. This takes O(d³) operations for the blossoms and O(d²) for the products at degree d, with fixed stack storage. An unresolved continuation cannot be repaired by splitting the interior.

The asymmetric unit example at shape 1 − 10⁻¹⁰ now takes 13 spans in both directions. The position error is bounded by 4.631 × 10⁻⁷ mm and the first derivative error by 8.385 × 10⁻⁵ mm per unit of v. The sign check succeeds over every overlap and both continuations. The second derivative bounds over the interior still reach 7.325 × 10⁵ and 6.406 × 10⁵ mm per squared unit of v. These bounds do not certify curvature. The comparison with the folded Curve, the oblique rim and the varying radius and width checks run at stations. The general Surface still needs the two contact certificates between stations, independent intersection checks and an inversion test.

### Contacts between stations

The [strip construction](../kernel/crates/geometry/src/blend_curvature/strip.rs) assembles the entire biquintic Surface. Each transverse control has a position and a rate along u. Interpolate each column and both support PCurves on the same longitudinal grid. A column is allowed to be stationary. Regularity belongs to the resulting Surface. For a closed turn the spatial net is periodic and each PCurve winds by its measured displacement.

For one fitted span of width h, use the smaller of the two upper bounds h sup |Sᵤ| and sup |Sᵥ| at the spring as the lever. It bounds the shorter length throughout the span. Keep this value on every subdivision of the proof. [ContactBudget](../kernel/crates/numerics/src/accuracy.rs) rounds each third of the local tolerance down. Compare the returned geometry directly with the support, so each comparison includes the errors from both fits. Position uses the same Curve and PCurve proof as the wall cuts. The normal difference times the lever and the second form difference times half the squared lever must each fit one share. A lower bound above the allowance at that lever proves that subdividing the check cannot certify the fit. An inconclusive interval at the resolution or subdivision limit remains unverified.

For a Surface let a and b be its two partials, A = |a × b| and n = (a × b) / A. The reciprocal vectors (b × n) / A and (n × a) / A give parameter components of the tangent projection of any world vector. Apply the oriented second form to those components, including its mixed term. Both forms now act on the same world vectors. A singular or unresolved basis supplies no certificate. This calculation includes the full inverse metric. Compare the oriented normals directly so a reversal is visible.

[The enclosure](../kernel/crates/geometry/src/surface_curve/contact.rs) first tries the values at nodes. Where each Surface is a plane, one polynomial piece over the box of its PCurve, or a type with a closed form (cylinder, cone, sphere, torus, extrusion of one polynomial piece), and each PCurve is a line, a conic or one polynomial piece over the interval, every derivative order is at hand ([the jets of closed forms](../kernel/crates/geometry/src/closed_form.rs)). Each component of the difference of the normals and of the three columns of the forms is then bounded by its values at the twelve Chebyshev nodes of the interval and its sixth derivative over it, as the rows are. At the nodes the difference is the true one; over the interval the sixth derivatives of both forms add up, since two enclosures do not cancel, but enter times the sixth power of the half width over 23,040. On the oblique rim this removes the deep subdivision of the contact proof: it took about 430 subintervals per proof with the mean value theorem.

Where a Surface or a PCurve has no such form over the interval, the enclosure takes the point derivatives at the middle station as given. Use the chain rule with derivatives of the Surface through fourth order and of the PCurve through second order to enclose the first and second partials and their rates on the interval. Use jets to propagate these bounds through normalization and the reciprocal bases. Apply the mean value theorem to the differences of the two normals and of the two matrices. This retains the cancellation at the middle station. The operator norm lies between the largest column norm and the upper bound from the Gram matrix. At a knot with a possible jump of the third derivative, an infinite fourth derivative bound leaves the whole third derivative enclosure in force.

A second upper bound removes changes of scale of the tangent basis from the leading error in the angle. For the two area vectors U and V and the two oriented unit normals n and m, |n − m| |n + m| = 2 |U × V| / (|U| |V|). Enclose W = U × V by W(0) + t W′(0) + t² W″(I)/2 about the midpoint on I. For each tangent T, differentiate T′ = Tᵤ u′ + Tᵥ v′ along the PCurve. Keep the signs of both partials and their rates on I. The bounded second derivatives suffice for the remainder even across a jump, provided the first derivatives are continuous. Use lower bounds for |U|, |V| and |n + m|. A vanishing lower bound leaves this estimate infinite. In particular a pair of opposite normals cannot pass through a small cross product. Take the smaller of the two upper bounds and keep the lower bound from the direct difference. The two estimates share the same partials and require constant space per interval.

On the oblique rim with shape 0.5 and radius 1.5 mm, 32 uniform spans over half a turn pass the positional check at the first contact. The curvature discrepancy at the free end exceeds its allowance. At 64 spans the 195 by 69 control net passes on both springs. The measured numbers of subintervals for the differential proof are as follows. The span counts are test inputs, with no minimum prescribed for the adaptive fit.

| Ball | Shape | Turn | Fitted spans | Cylinder | Plane |
|---|---:|---|---:|---:|---:|
| Radius 1.5 | 0.5 | Half | 64 | 932 | 477 |
| Radius 1.5 | 0.5 | Full, periodic | 128 | 1856 | 954 |
| Radius 1 to 1.5 | 0.3 | Half | 64 | 944 | 487 |
| Width 1 to 1.5 | 0.3 | Half | 64 | 960 | 490 |
| Radius 1 to 1.5 | 1 | Half | 64 | 944 | 487 |

The proof costs O(n) derivative enclosures for n subintervals, with a stack proportional to the bisection depth, in addition to the position proof. It covers the two contacts. The remaining work includes certifying the interior against the moving reference, extensions, support transitions, additional crossings and the checks on the final trimmed Body. The operation still uses the folded construction where it applies.

### Following an earlier round

The contact proof compares two images of a spring. The images can drift together. On the first unsupported Edge of both F4 files a single fit with 128 spans passed both contact checks. At the midpoint u = −3.95767043 the fitted plane spring was 0.0000256611 mm from the prescribed station. On F3 the same comparison at u = −1.18730113 gave 0.0000207067 mm. Both exceed the linear resolution. Even 192 spans with nodes at the joints gave midpoint errors around 0.00000963 and 0.00000777 mm, above the fitting budget.

Both rims lie on an extrusion of an earlier G2 Curve C with two jumps in its third derivative. For an orthogonal cut the spring in the plane is C + r n for a signed distance r and the in-plane unit normal n. With an arc length parameter n′ = −κ T. The jump of the second derivative of the spring is −r Δκ′ T. Matching positions and first derivatives across that joint still leaves a jump in parametric acceleration. An internal knot of a C2 fit forces equal accelerations. The [boundary rule](#construction-and-boundary-cases) requires separate fits where those derivatives differ.

The first rim has joints at u ≈ ±3.926990817 and the second at ±1.178097245. Extrapolating one-sided section velocities from distances 10⁻⁶ and 2·10⁻⁶ in u at the springs and the middle gave agreement to 2·10⁻¹¹. The largest differences in acceleration were 0.06981 and 0.62589 respectively. The same jumps appeared with a step of 10⁻⁸. This evidence concerns the parameterization. A crease would require a change of tangent plane.

The following diagnostic used the same first Edges as [the station comparison](#measurements-on-the-six-files). It let the two held polynomials include the common continuation in the clamped v range. For the two extrusions it fitted each third of the original interval separately, with the breaks checked against the joints in the spring coordinates. At each u midpoint it solved for the reference station again and bounded displacement and forward motion across the v overlaps, including the continuations. The last two columns count certified contact subintervals across all the fitted spans.

| First stop | Spans along | Controls across | Largest midpoint bound in mm | A | B |
|---|---:|---:|---:|---:|---:|
| F37, both lofts | 64 | 87 | 3.59e−7 | 3294 | 3304 |
| F4, second round | 3 × 32 | 21 | 1.33e−8 | 1678 | 1474 |
| F5, mouse | 16 | 63 | 3.42e−7 | 128 | 260 |
| F3, step corner | 3 × 32 | 63 | 1.21e−7 | 770 | 1598 |

All these midpoints had forward motion. A midpoint can disprove a fit. Passing this check leaves the rest of each u interval, matching the independent boundaries and checking the rest of the Edges open.

An [independent polynomial test](../kernel/crates/geometric-algorithms/src/blend_build/curvature_tests/transverse/longitudinal/joint.rs) reproduces the failure with a straight line meeting the planar Curve (t − a²t⁵/5, 2at³/3), a = 1/16, extruded in Z and cut at right angles. At the joint the Curve has two continuous derivatives. Both springs pass the contact checks on a single C2 fit, yet the plane spring misses its requested position by 0.00001341 mm. The split fit uses the same stations and the same transverse basis. Each side takes its own acceleration at the shared station.

Here the speed w = 1 + a²t⁴ is polynomial and at least one. With D = Z × C′ the exact sweep is C + y D/w + z Z for the folded coordinates y and z of one section. Multiplying the position residual by w gives a tensor product polynomial of degrees nine and five. The test checks its Bernstein coefficients and the dot products of the transverse derivative hulls on every overlap, including the continuations. Both sides meet the position and forward motion requirements over their complete rectangles. This is an analytic comparison for this particular sweep. For other support pairs the exact section generally varies along the band.

### Adaptive rows

The [station table](../kernel/crates/geometric-algorithms/src/blend_build/longitudinal.rs) follows the same branch throughout a fit. The existing profiles and the [curvature fit](../kernel/crates/geometric-algorithms/src/blend_build/curvature_fit.rs) now use the same march from the nearest known station, midpoint checks, subdivision, stall detection and trial merges. A merge tests every known station and every interval of the trial. A failed trial restores at least one node. If it restores them all the last accepted fit stands. Previously this step could solve the unchanged system again and keep doing so if a check away from the original midpoints failed.

The unit of acceptance is the whole interpolant. Test the stations on every span before asking for interval bounds. Any missed station requires a new interpolant, so interval proofs on the other spans of that candidate would be discarded. The same order applies when removing stations. A candidate advances to the interval checks only once all its station errors meet the budget. The checks then cover every span of that candidate and every patch of each accepted row. An upper bound exceeding the budget already disqualifies the proof interval even if the remaining patches have zero error.

On the regular spans of the net, contract the control rows at the precise midpoint and bound the discrepancy over the whole transverse Curve and its continuations. Compare the positions of both images of each spring to the prescribed contacts. A passing estimate also needs a contact certificate on each fitted interval. On a failure split the span, solve the new global system and test every span again. Coarsening is subject to the same contact checks. Keep the original lever on all subdivisions of a proof. A change to the fit inserts new exact stations and makes a new Surface.

The distinction matters on the half turn of the oblique rim with shape 0.5. Refining from positional checks alone gave 20 spans with a largest midpoint bound of 6.30 · 10⁻⁷ mm. On the first spring the curvature error was at least 3.37 · 10⁻⁵ per mm on the interval [0, 0.00306796]. Half that error times the squared lever of 0.545 mm exceeds the contact share of 3.33 · 10⁻⁶ mm. Refinement with the contact checks gave the first row below. Counts A and B are the numbers of subintervals for the final differential checks. The adaptive nets need fewer rows than the [uniform fits](#contacts-between-stations) but the larger fitted spans can cost more to verify.

| Ball | Shape | Turn | Fitted spans | Exact stations | Largest midpoint bound in mm | A | B |
|---|---:|---|---:|---:|---:|---:|---:|
| Radius 1.5 | 0.5 | Half | 24 | 49 | 4.45e−7 | 3364 | 1573 |
| Radius 1.5 | 0.5 | Full, periodic | 32 | 65 | 6.07e−7 | 8294 | 3806 |
| Radius 1 to 1.5 | 0.3 | Half | 23 | 47 | 4.99e−7 | 3727 | 1654 |
| Width 1 to 1.5 | 0.3 | Half | 21 | 43 | 3.53e−7 | 2532 | 1606 |
| Radius 1 to 1.5 | 1 | Half | 22 | 47 | 3.65e−7 | 3781 | 1678 |

The [polynomial joint](#following-an-earlier-round) used one span on the straight part and four on the curved part. A single Bernstein hull on [1, 1.25] × [0.5, 1.375] gave 1.0037 · 10⁻⁶ mm, just above the fitting budget. Restricting the same polynomials to either side of the midpoint gives a bound within budget on every rectangle. This proves the position and forward motion there, including the continuations. The signed material check also excludes a return to the extruded wall at a remote station. On the entire profile C the x component of the derivative is at least m = 1 − a² and the second derivative has length at most M = 4a(1 + a). For a point C(t) + y N(t) the squared distance to C(s) is at least y² + (m² − |y| M)(t − s)² by Taylor’s formula for the projection on N(t). The Bernstein coefficients bound |y| on every section piece and continuation with |y| M < m². Thus the local y coordinate gives the signed distance to the entire extrusion, including across the joint. The signs of y and z on the folded section and the displacement bound on the fitted Surface then exclude additional crossings beyond the modelling tolerance.

The analogous whole-band proof on general supports remains open. The production operation still refuses the general G2 Surface.

### The same course by radius and by width

A width law determines the distance between the two spring points at each fraction of Edge length. Previously the build measured length only for a varying radius. The missing measurement was represented by zero and the width solve then used the first value everywhere. This affected the section inputs of both ordinary and curvature-continuous bands. A check of how well the fitted Surface met its own springs could pass while the springs were in the wrong places. The oblique width measurements in the tables above have been repeated with the corrected input.

[Measure the Edge](../kernel/crates/geometry/src/blend_surface/assembly.rs) whenever the section varies. [Evaluate the law](../kernel/crates/geometric-algorithms/src/blend_build/system.rs) at the resulting fraction, including the first two derivatives with respect to the section parameter. Continuing the polynomial beyond the controls can take the size through zero. A regular section requires a positive size above linear resolution before solving for the ball. A prescribed apex is a separate boundary condition. No extrapolation may supply a negative initial radius to a constrained solve.

On a right angle, width w and radius r give the same springs for w = √2 r. With r growing from 0.75 to 1.5 mm over 1 mm, the [independent layout](../kernel/crates/geometric-algorithms/src/blend_build/curvature_tests/transverse/longitudinal/joint.rs) scales by f(u) = (1 + u)/2 from the full-size section. The reference on the sweep is C + f (y D/wₛ + z Z), where wₛ is the speed of the Edge and D = Z × C′. Multiply the Bernstein coefficients of D by the affine polynomial f and elevate f separately for the height term. Both input laws now pass the position and forward motion checks over every rectangle, including both continuations. They also pass both support checks. Before the correction the chord input held r = 0.75 mm even at the far end.

For a [circular Fillet on the block](../kernel/crates/features/src/fillet_tests.rs), set the end radii to 1 and 2 mm on the 20 mm Edge. The removed volume is 20 (1 − π/4) times the mean of r², which is 7/3 for straight interpolation and 2 + 13/35 for smooth interpolation. Both radius and width controls agree with these integrals within 10⁻⁶ mm³. The [section checks](../kernel/crates/geometric-algorithms/src/blend_build/width_tests.rs) also compare both contacts, the width and its rate and the fitted Surface. These tests use prescribed positions independently of the fitted contacts.

### Fitting across changes of support derivatives

The station grid now admits required nodes. They survive every trial merge. On either side of such a node the longitudinal interpolants have independent accelerations. They share the same grid in v. Interpolate the columns and spring PCurves from the original Bézier polygons of the Hermite solve. The trip through power coefficients displaced two end controls by about 10⁻¹⁶ mm on the polynomial sweep. The shared position controls are now identical, including the continuations. The [joint test](../kernel/crates/geometric-algorithms/src/blend_build/curvature_tests/transverse/longitudinal/joint.rs) checks them directly.

At a transverse joint, take the support derivatives on the incident side and keep the centre, springs and motion at the solved station. The [station evaluator](../kernel/crates/geometry/src/blend_curvature.rs) now uses the interval of the fit for both construction and remeasurement, including at the first and last station of a selection. A split at a known joint therefore keeps the same one-sided derivative as an internal boundary. Carry the preceding position row while solving for the two velocities independently. Verify the resulting restriction against the prescribed section on **both** sides. This experiment assumes a shared first derivative of the contact parameters, a resolved transverse crossing and compatible sections. It does not settle a contact along a joint or one at which the ball itself needs two motions.

For an independent check, tilt the plane of the polynomial sweep to have normal (X + Z)/√2. The trace at the joint now sees half the curvature of the profile. Its two limits are zero but the derivatives of that curvature are 0 and 2a. Both sections coincide. The measured velocities differ inside the section and agree with the rates of those two analytic layouts. A common velocity would lose this distinction.

The following experiment used the [same first unsupported Edges](#measurements-on-the-six-files). It intersected the provisional spring PCurves with the reported support joints and corrected each transverse crossing by the solved spring coordinate and its rate. On the loft this changed a parameter residual of 2.64 · 10⁻⁹ to below 2 · 10⁻¹⁴. The corrected stations are at about 2.02103011 and 77.97896989. On the earlier rounds the two stations are those of the [extrusion test](#following-an-earlier-round). Re-evaluating the two section limits at 129 places in v gave differences of at most 1.53 · 10⁻¹³ mm in position and 8.17 · 10⁻¹⁵ in velocity per unit u.

| First stop | Spans along u | Exact stations | Controls across | Largest midpoint bound in mm | Largest sampled position gap in mm | Largest sampled difference of unit normals |
|---|---:|---:|---:|---:|---:|---:|
| F37, both lofts | 1 + 18 + 1 | 41 | 87 | 3.85e−7 | 0 | 1.23e−13 |
| F4, both second rounds | 8 + 6 + 8 | 61 | 21 | 2.22e−7 | 1.48e−14 | 7.11e−13 |
| F5, mouse | 8 | 17 | 63 | 3.64e−7 | No joint | No joint |
| F3, step corner | 9 + 10 + 9 | 57 | 63 | 7.77e−7 | 0 | 7.67e−13 |

Both full spring intervals passed the contact certificates on every piece. The midpoint bounds cover the whole section at each tested station. The seam comparisons used 257 places including the continuations. Independent transverse grids on the loft had given a position difference of 3.50 · 10⁻⁸ mm and a normal difference of 1.94 · 10⁻⁶. The measurements do not certify every interior section, every seam normal or subsequent features. The diagnostic only used the arc solver to supply the ball data.

For the oblique cylinder the [adaptive test](../kernel/crates/geometric-algorithms/src/blend_build/curvature_tests/transverse/longitudinal/adaptive.rs) also checks the actual fitted patches over every rectangle. The cone of the Bernstein coefficients of the normal numerator must resolve a direction. Split the two outer spans at their springs. Apply the implicit levels at ±`FIT_ACCURACY` to each resulting patch with outward rounding. Exclude the wrong side everywhere. In a patch touching a spring, read the coefficients of the other level from the spring outwards. For any fixed u they are convex combinations of the corresponding columns. The first is strictly negative and the last strictly positive after orientation. In every consecutive pair the earlier one is negative or the later one positive. This proves one exit from the tolerance interval. The other patches stay strictly beyond that level. This establishes the intended material at fitting resolution, including across the usable continuation, on the five oblique tests above. The [moving comparison](#a-moving-reference-over-the-whole-strip) now covers the intervals between stations.

### Tangency across the shared section

On each shared section, pair the two [Surface Curves](../kernel/crates/geometric-algorithms/src/blend_build/curvature_tests/transverse/longitudinal/adaptive.rs) at corresponding v, including the continuations. Compare the positions and the oriented unit normals over every interval of the common basis. Use the same length allowances as at a spring. The second-order allowance stays unused because only tangency is being checked. Take an upper bound on the travel in u over the incident longitudinal span and the travel per unit v. In each direction use the larger bound from the two sides. Take the shorter of the two resulting lengths as the lever. Keep that lever on every subdivision. The work is linear in the number of intervals in the proof, with a stack proportional to its depth.

The [polynomial joint](../kernel/crates/geometric-algorithms/src/blend_build/curvature_tests/transverse/longitudinal/joint.rs) meets this bound. For the tilted plane use the two independent velocities at the joint. Extend each section linearly in u with its own velocity. That preserves its entire tangent plane field on the join. The two sides have identical positions there. The lower bound on their normal difference proves a crease. Doubling the first velocity instead preserves every tangent plane and passes the same check. Failure to resolve an upper bound alone would leave the question open.

On the first unsupported Edge of each of the six files the ten internal joins all passed over their full length with the [combined normal bounds](#contacts-between-stations). The numbers below count differential intervals after subdivision. They replace the sampled comparison for tangency. The [moving comparison](#moving-checks-across-the-six-files) now checks the interior of the fitted strips in isolation. [The full pass](#all-general-edges-reached-on-the-first-pass) also requires checks across changes of Edge.

| Input | First join | Second join |
|---|---:|---:|
| Each F37 loft | 412 | 412 |
| Each F4 second round | 253 | 253 |
| F5 mouse | No joint | No joint |
| F3 step corner | 249 | 247 |

### Keeping the verified reach

Each successful proof interval supplies a position bound and two guaranteed extensions in v. Take the largest error and the least extension on each side over all intervals of a row, then over all rows of that strip. The [station fitter](../kernel/crates/geometric-algorithms/src/blend_build/longitudinal.rs) keeps the checks together with the trial that produced them, including through coarsening. Discarding a failed merge discards its bounds. No second solve is needed to recover them. For n spans this costs n check results per trial, 32 bytes per span for this proof and no element storage for profiles with no extra result.

Use the [inward-rounded range](../kernel/crates/geometric-algorithms/src/blend_build/curvature.rs) [−1 − reach₀, 1 + reach₁] after the full polynomial checks. The [NURBS Surface](../kernel/crates/geometry/src/nurbs_surface.rs) records the rectangle of available data and the limits of its open sides. A general net starts with its knot rectangle and any poles. A finite fit ends at its supplied data. Every side uses the same search bound and extends only as far as the regular extension of that side. The fitted data have no such extension. Data limits remain distinct from geometric failure. This adds 32 bytes per Surface over the earlier pole flags. All knots and control points stay unchanged. A periodic direction keeps a full turn. Placement, refinement and restriction carry the limits. The tests include a restriction through the seam and a cut wholly outside the available data.

### Inversion over the fitted pieces

The [inverse check](../kernel/crates/geometry/src/nurbs_inverse.rs) covers the entire knot rectangle, including both continuations. It first verifies the shared boundary rows and transverse knots between pieces. Within any rectangle, integrate the two partials along the straight segment joining two parameter pairs. With A and B the averages of Sᵤ and Sᵥ, the displacement is ΔP = Δu A + Δv B. This holds across a change of derivative if the two pieces coincide on the join. A and B lie in the convex hulls of their respective derivative controls on the intervening patches. Use the [signed ranges](../kernel/crates/geometry/src/bernstein.rs) of those controls, with outward rounding starting from the extracted patches as in the other spline bounds. A positive lower bound for |A × B| proves uniqueness on the rectangle. The upper bounds for |B| / |A × B| and |A| / |A × B| bound |Δu| and |Δv| per unit of separation in space.

Index the control boxes in a [BoxTree](../kernel/crates/numerics/src/box_tree.rs). Test every pair within linear resolution, including each patch paired with itself. For each pair include every intervening patch in the parameter rectangle. Across a periodic seam take the lift covering fewer longitudinal spans. A second preimage of any point would give an overlapping pair, and the bound there would force both parameters to agree up to the period. Conversely, an unresolved bound gives no conclusion. The negative control extrudes the planar cubic (3t², 3t³ − 3t) from t = −1 to t = 1. Its partials are independent on each of eight spans. The two terminal patches share an entire line with distinct parameters. The pair check refuses to certify them.

For n patches the index takes O(n log n) time and O(n) space. Each query also stores its hits. The work after the queries is proportional to the total number of patches in the intervening rectangles, which can reach O(n³) for overlapping boxes. The five oblique tests have 19248 candidate pairs. The joined polynomial sweep has 119 and the two straight controls have 11 each. The independent projection uses the kernel's nearest-point search over each complete fitted piece without a station hint. Check the centre of every patch, each spring, both outer limits and the middle of the section at each longitudinal span boundary. Re-evaluate the Surface at the returned parameters, check the spatial target of 10⁻⁸ mm and require the parameter errors to lie within the corresponding inverse bounds. All 3501 projections passed with a largest spatial error below 6.21 · 10⁻¹⁰ mm.

The same experiment over the first unsupported Edge of each file gives the following results. Bounds and errors are rounded up. The travel parameter u belongs to the individual Edge. The normalized section parameter v is dimensionless.

| Input | Patch pairs | Bound on absolute Δu per mm | Bound on absolute Δv per mm | Projections | Largest spatial error in mm |
|---|---:|---:|---:|---:|---:|
| Each F37 loft | 3922 | 1.518 | 0.168 | 680 | 3.79e−10 |
| Each F4 second round | 616 | 15.211 | 2.328 | 264 | 3.78e−14 |
| F5 mouse | 718 | 1.207 | 0.427 | 208 | 4.25e−13 |
| F3 step corner | 2700 | 1.621 | 1.250 | 728 | 2.49e−14 |

This establishes uniqueness of the inverse on each of these fitted strips under the kernel's extraction convention. It checks the projection algorithm at known points. Neither test compares the interior to the moving reference, decides where to trim the strip or proves clearance from other bands.

### Tangency of the prescribed sections

For a join at which the support changes its third derivatives, check the [one-sided limits](../kernel/crates/geometric-algorithms/src/blend_build/curvature_tests/transverse/longitudinal/joint.rs) before comparing the fitted bands. Take the union of the breaks of the two sections. Use the original polynomials to form the positions and partials, then restrict each polynomial to each overlap. Two corresponding breaks can be less than one parameter resolution apart. The derivatives retain their original scale even on these short overlaps. Constructing a separate Surface for each overlap would require representing that width in a knot vector.

Compare the position using the Bernstein coefficients of the difference. For each partial on each side, divide its controls by one positive upper bound on its speed. The directions are unchanged. Keep the unscaled bounds for the contact lever. Denote the scaled partials by x and s on the first piece, y and t on the second. Enclose x − y and s − t by the signed differences of corresponding controls. With A = x × s, B = y × t and D = A − B, enclose D as (x − y) × s + y × (s − t). Let δ = D · (A + B) / (|A| + |B|). Then δ = |A| − |B| and the difference of the two unit normals is (D − δ B / |B|) / |A|. Use the [same bisection and acceptance rule](../kernel/crates/geometric-algorithms/src/check.rs) for this difference as for the returned Surface. This only tests the tangent planes. The two spring checks still need the second forms.

The controls include a change of speed by a factor of two, with distinct breaks separated by less than their parameter resolution, in both comparison orders. The tilted sweep supplies matching positions with a proven crease. The untilted sweep supplies a smooth joint. Comparing tilted to untilted detects different positions before testing the normals. Each interval uses a fixed number of coefficients and the storage for a depth-first bisection.

### All general Edges reached on the first pass

Use an isolated build to record the general G2 Edges in each chain of the failing pass. Continue the measurement after an unsupported Edge without changing the result of the operation. The circular solver provides ball data only. Reconstruct the prescribed G2 sections, fit the nets and test the springs, inverse and internal joins separately for every such Edge. Several files also have Edges with exact folded bands. The table counts only general Edges in this pass. It excludes later passes that need a preceding result.

| Input | General Edges | Longitudinal spans | Patch pairs | Projections | Largest spatial error in mm | Internal joins passing tangency |
|---|---:|---:|---:|---:|---:|---:|
| Each F37 loft | 4 | 80 | 15688 | 2720 | 3.79e−10 | 8 of 8 |
| Each F4 second round | 4 | 88 | 2464 | 1056 | 4.63e−14 | 8 of 8 |
| F5 mouse | 8 | 305 | 43261 | 10482 | 9.52e−9 | 6 of 8 |
| F3 step corner | 1 | 28 | 2700 | 728 | 2.49e−14 | 2 of 2 |

Both spring checks and the inverse bound passed on all 25 general Edges. The fitted and prescribed tangent checks agree on which 40 of the 42 internal joins pass. The fitted comparison covers the available continuations. The prescribed comparison ran both between the springs and with the continuations. The two discrepancies occur between the springs. On the sixth and eighth Edges of the mouse chain the first failing fitted interval is near v = −0.625 and v = −1.286 respectively. A first unverified interval can straddle the acceptance threshold. For independent witnesses inside the band, use the fitted span's lever at the following transverse places. Measure the unit normals of the two exact layouts using the one-sided rates. Compare with the normals of the two actual fitted patches.

| Edge in chain order | u | v | Lever in mm | Exact difference times lever in mm | Fitted difference times lever in mm |
|---|---:|---:|---:|---:|---:|
| Sixth | −13.731789503 | −0.234375 | 0.217792 | 5.55794e−6 | 5.55794e−6 |
| Eighth | −13.927705116 | −0.1875 | 0.317947 | 7.07494e−6 | 7.07494e−6 |

The allowance is one third of 10⁻⁵ mm. Both gaps exceed it. The largest sampled difference in position of the original sections at these two joins was below 1.6 · 10⁻¹⁴ mm. Refining the approximation of an unchanged section cannot remove the underlying difference in normals. Reducing the longitudinal span can change the lever and consequently the numerical judgement. Keep the incident spans and the physical discrepancy with each measurement.

### The mouse at a change of Edge

The preceding feature rounds the four vertical Edges of a drafted block with an 18 mm curvature-continuous profile. The next feature requests a 4 mm curvature-continuous round around the free-form top. The eight transitions between selected Edges are different from the eight internal joins above. On the nominal Edge ranges the largest distance between corresponding end points of the two fitted sections at 257 equally spaced places ranges from 0.000553 to 0.002118 mm per transition. The largest error is at the spring on the side wall each time. Repeating the measurement on the unprojected layouts gives the same gaps. The centres are 0.00000927 to 0.00005593 mm apart and the other spring is at most 0.00005514 mm apart.

An independent diagnostic takes the rolling ball and the two contact paths through the existing change of support. Stop before sewing. This gives 16 pieces. Each of the four pieces on the older rounds splits into an entering planar stretch, the stretch on the round and an exiting planar stretch. Recompute the exact G2 section at both ends of each of the 16 joints and compare again at 257 places. The largest sampled gap is 3.03 · 10⁻⁹ mm. This establishes that the traced changes of support explain the positional discrepancy at the nominal ends. It does not settle tangency or remove the internal changes in section velocity.

#### Sewing the mouse on the original supports

On Edge 31 the spring of the third band crosses a simple knot of a quintic Surface. The correction rectangle straddles the knot at u ≈ 35.12380 mm. With only a third-order remainder the proof ran out of subdivisions on [35.12361340, 35.12380169] mm. The [continuity of the third derivatives](#smooth-support-enclosures-on-the-original-geometry) permits a fourth-order remainder across the knot. This Edge now fits in 18 rows and 80 proof intervals.

The eight original Edges fit in 392 rows and 3310 proof intervals before changes of support. The tracer retains 16 pieces and checks both springs of each. Sewing reaches F6 Hollow 1, which stops at the limit of the Surface of Face 43. The diagnostic replay took 257 seconds. The following comparison uses the unchanged located input up to each feature.

| Last feature | Earlier volume in mm³ | Current volume in mm³ |
|---|---:|---:|
| F2 Extrude | 134935.48099 | 134935.48099 |
| F3 Freeform | 144979.84132 | 147686.53052 |
| F4 Fillet 1 | 137389.12760 | 140097.71048 |
| F5 Fillet 2 | 136819.53462 | 139574.02613 |

The first geometric difference is already present at [F3 Freeform](fwpart-coverage.md). F5 removes 523.68434 mm³ here and 569.59298 mm³ on the earlier Surface. Those differences prevent using the earlier volume as a validation of this Fillet. The delivered strips are smooth fits through interior support knots. The [one-sided limits](#tangency-and-the-length-used-for-comparison) of the prescribed sections and the required continuity between adjacent strips need separate verification.

### Separating projection error from a change of tangent plane

Keep those 16 intervals and use the same one-sided section velocities as in the internal check. Compare the prescribed sections at each joint, the two independently projected ends and a second fit using a common transverse spline space. Keep the longitudinal spans when comparing the tangent planes. The counts give the joints passing the complete first-order check between the springs.

| Meeting | Joints | Prescribed | Independent fits | Common grid |
|---|---:|---:|---:|---:|
| Two selected Edges with the same pair of supports at the meeting | 8 | 8 | 5 | 8 |
| A plane and an older round exchange the side contact | 8 | 0 | 0 | 0 |
| A change of third derivatives inside an older round | 8 | 6 | 6 | 6 |

The fourth piece meeting the fifth illustrates a projection error. At 257 equally spaced places the independent ends differ by at most 1.78 · 10⁻⁷ mm in position. The largest sampled difference of the prescribed unit normals is 4.80 · 10⁻¹⁰. Yet at v = 0.310546875 the fitted normal difference times the 3.13912 mm lever is 4.69 · 10⁻⁵ mm. The prescribed value at the same place is 1.15 · 10⁻¹¹ mm. Project just the two incident stations together, share their position row and keep both velocity rows. With 69 controls across the section the largest sampled normal difference drops to 7.75 · 10⁻¹². This two-station test recovers tangency at all eight meetings on unchanged supports.

At the eight actual changes of support the largest sampled difference of the prescribed normals at each meeting ranges from 1.51 · 10⁻⁵ to 7.17 · 10⁻⁵. At witnesses between the springs the prescribed differences times their fitted levers range from 9.00 · 10⁻⁶ to 7.78 · 10⁻⁵ mm. Each exceeds the 3.33 · 10⁻⁶ mm allowance. The spring curvature can be continuous while its rate along the spring jumps. That rate enters the velocity of the interior of a curvature-matched section. Sharing the position row preserves the two different tangent planes.

For the last column, refit all 333 stations of the 24 strips on one transverse grid. Copy each preceding end position row to the next start, including at closure. Project the velocity on each side independently. Reuse the 309 longitudinal spans and the spring PCurves. Both complete spring checks pass on every strip. At every station and span midpoint the section check resolves forward motion and bounds the largest displacement by 9.34 · 10⁻⁷ mm. Including the continuations gives the same join counts. The common grid takes 126 controls across the section and raises the storage for three coordinates per control from 2,083,752 to 3,020,976 bytes. This counts 3n + 3 rows for each open strip of n spans and excludes knots, PCurves and temporary storage.

This diagnostic isolates what a common projection can recover. It does not bound the section error throughout each longitudinal span or establish the cost for an arbitrary chain. At the ten remaining meetings a smooth result would require changing the prescription or proving the offending portion is trimmed away. Preserve the one-sided limits when testing a proposed boundary. Neither agreement at the springs nor a successful projection establishes tangency across the interior.

### Resolution of the two joints

**Approved on 2026-12-17.** Preserve the layout equations and the length criterion for merging the joints of the middle. Use the kernel parameter resolution at the length T of the section as the resolution of that length test. This replaces the purely relative threshold εT with the existing parameter resolution ε(1 + T), where ε is the parameter resolution at unit scale without its relative term. The folded Curve has parameter interval [−T/2, T/2]. The same length tolerance must resolve two separate knots everywhere in this interval and keep the normalized width at least 2ε. It need not depend on the position or sign of the individual joints.

| Evidence | Representation |
|---|---|
| The middle exceeds the resolution of the section and its control differences establish forward motion | Use the middle with both joints. |
| The middle is within that resolution, including at shape 1 | Use the existing common joint. Both transitions take the same position, tangent, curvature and rates there. |
| The layout or the direction cannot be resolved | Reject the unresolved section. A failed fit on a resolved interval cannot erase the middle. |

The distinction is measurable on a 1 mm ball turning through 0.1 rad between a trace of signed curvature −0.5/mm and a line at shape 1 − 10⁻¹¹. The section length is 0.1000310174 mm. The old relative criterion keeps a 4.54674 × 10⁻¹³ mm middle. Its two knot parameters near −0.01000354 mm lie within the knot tolerance, so even the exact folded Curve fails. Reducing the reach of either transition cannot separate them. The change costs one resolution evaluation per layout with no extra storage. Check both orientations, scale and the folded and fitted geometries on each side of the limit.

The [section layout](../kernel/crates/geometry/src/blend_curvature.rs) now uses the resolution of the full length. For this short turn the two joints merge at 1 mm and stay separate at 100 mm in both orientations. The exact folded Curve has positive forward derivatives at the joints and between them for both G2 and G3. The [translated G2 fit](../kernel/crates/geometric-algorithms/src/blend_build/curvature_tests/transverse.rs) agrees with the folded Curve in position and direction at both scales and through the limit of one joint.

### Whole rectangles on an earlier round

The [orthogonal sweep test](../kernel/crates/geometric-algorithms/src/blend_build/curvature_tests/transverse/longitudinal/joint.rs) now checks an arbitrary regular polynomial quintic in the horizontal plane against the fitted band. Extrude the Curve C in Z and cut the wall with a plane perpendicular to Z. Each normal section has two straight traces, including where the curvature along C changes. Take the normal N = (Z × C′)/|C′|. With a positive scale f affine per longitudinal interval and y, z measured on the reference section, the prescribed point is C + f (y N + z Z). This form does not require the speed |C′| to be polynomial.

On each overlap in v take one Bernstein control of the fitted Surface in v and subtract C. Denote the horizontal part of the resulting polynomial in u by R. Project it onto the tangent and N to obtain t and n. For the corresponding reference control the prescribed normal displacement is a = f y. Form the two numerators R · C′ and R · (Z × C′) by Bernstein products. Bound their quotients by the speed. Bounding n − a directly loses the cancellation between nearly equal quantities. A second enclosure follows from (n − a)(n + a) = R · R − a² − t². Subtract the coefficients of the polynomials before taking hulls. Intersect the two enclosures. If the denominator contains zero the second enclosure is unbounded. The other components are t and the vertical residual. The largest displacement bound of the controls bounds the whole interval in v. Compare the derivative hulls on the same rectangles using both limits of the speed interval in |C′| ∂P/∂v. Include the continuations of the two outer polynomials.

To check the distance to the entire wall let Q = C + y N for a fixed offset y in the range of the scaled section. Then Q′ = m C′ with m = 1 − y κ. The derivative in s of |C(s) − Q(t)|² is 2 C′(s) · (Q(s) − Q(t)). For a positive lower bound m₀ on m, the constant part of the integral contributes m₀ |C(s) − C(t)|². Bound that chord below by projecting all tangent controls onto one fixed axis. The remaining term is the integral over the triangle between s and t of twice (m(u) − m₀) C′(s′) · C′(u). Use the range over the whole run, including across both joints. A positive lower bound on the sum divided by (s − t)² establishes that the unique nearest station is t. Thus the local offsets give the actual signed distances to the two supports of the prescribed sweep. The positional error bounds the loss of clearance in the fit.

The two right-angle profiles reproduce the earlier round at shape 0.5. The 10 mm one turns towards the new 3.5 mm round at shape 0.6. The 3 mm one turns away from the new 3 mm round at shape 0.5. All sizes are middle radii. Each test constructs the earlier Curve from the layout and uses its two inner knots as the breaks of the new fit.

| Profile | Longitudinal spans | Controls across | Bound on displacement in mm | Lower bound on the squared distance increase divided by (s − t)² |
|---|---|---:|---:|---:|
| F4 second round | 8 + 6 + 8 | 21 | 2.25 × 10⁻⁷ | 0.0574 |
| F3 step | 9 + 10 + 9 | 63 | 8.60 × 10⁻⁷ | 0.4933 |

Both bounds are below the fit allowance of 10⁻⁶ mm. The independent spring and inversion checks use the same fitted Surfaces. These are local reconstructions of the two profile families. They do not prove the subsequent cuts or the feasibility of the entire feature. The argument does not apply when the traces in the section plane change shape, as they do on the loft and mouse. The offset bound costs one signed curvature range per half-span and storage linear in the longitudinal spans. The position and direction tests cost fixed degree polynomial products per rectangle and overlap.

### Sharing the transverse factorization

For a fixed grid the collocation matrix and the free controls are identical at every station. The [spline projection](../kernel/crates/geometry/src/fit.rs) now factors the normal equations once. Each row supplies the values of the held controls and the samples for the right hand side. Moving the anchor of a line constraint also moves the origin of its free displacement, including in periodic copies. The [transverse fit](../kernel/crates/geometric-algorithms/src/blend_build/curvature_tests/transverse.rs) uses one such projection for the positions and velocities of all stations. Inserting a knot changes the matrix and requires a new factorization.

For m controls, s samples, degree p and N stations, building and solving the open banded systems costs O((m + s) p² + 2N (m + s) p) per grid with O((m + s) p) working storage in addition to the results. At 17 stations this builds one system in place of 34. This count excludes section evaluation, knot insertion and the comparisons against the reference polynomials.

On one pinned CPU in the optimized test profile, alternate the old and new implementations for eight runs each. Each run sums the time inside the fit for the eight constant-radius shapes and the three shapes at each of varying radius and varying width on the oblique rim. The median fell from 720.7 to 656.9 ms. All 112 pairs of reports agree on the span count, both reaches, error bounds and orientation. These are prototype timings. They exclude tracing and sewing.

#### The transverse projection in the geometry layer

[CurvatureFit::project](../kernel/crates/geometry/src/blend_curvature/projection.rs) now produces the paired control rows. It retains a single basis and a [SectionResidual](../kernel/crates/geometry/src/blend_curvature/projection.rs) over all stations. The same [comparison on Bernstein controls](../kernel/crates/geometry/src/bernstein.rs) is used for individual overlaps, joint tangents and extension derivatives. Coefficients of a derivative are formed before restriction, including for an overlap as narrow as one representable parameter. The common basis for adjoining fits keeps the union of the interior knots and the intersection of the end continuations. Transfer and interpolation can introduce new errors, so the resulting Surface still needs the checks over the complete strip.

In a side-by-side run of the earlier prototype and the geometry implementation, vary the opening by 1/8 radian and one trace curvature from zero to −0.05 per mm over 33 stations. The shapes 0.1, 0.3, 0.5, 0.9, 1 − 10⁻¹⁰ and 1 require 27, 24, 17, 15, 18 and 18 spans respectively. The knots, all control coordinates and the maximum position bounds match bit for bit. Extracting one comparison piece at a time saves the previous array of 0.73 to 1.31 MB per fit at those sizes. This counts only the storage for the extracted polynomial pairs. At shape 0.5 the maximum position bound is 3.849 × 10⁻⁷ mm.

#### Interpolating the strip and its two PCurves

The [geometry implementation](../kernel/crates/geometry/src/blend_surface/interpolation.rs) now constructs a checked biquintic Surface from a sequence of fitted rows. [The longitudinal equations](../kernel/crates/geometry/src/pieces.rs) depend on the station parameters, periodic closure and which ends are held. One factorization supplies every column. Each new column overwrites the same right hand sides, acceleration and polygon buffers. Write its [quintic controls](../kernel/crates/geometry/src/nurbs.rs) directly into the control net. The constructor checks regularity once on the complete Surface. A constant trajectory of one control is admissible. A collapsed Surface fails at the singular parameter.

The ordinary fit, the band and the support PCurves now use the same end data. A held end supplies position, velocity and acceleration together. A periodic grid solves the first station once. Its spatial columns repeat and each support PCurve takes its own winding in the unwrapped chart. Each PCurve has a separate regularity check. Both its chart and the sign of the retained contact still belong to the caller. The checks include different windings on the two supports, a repeated periodic section, an irregular grid on S(u,v) = (u, v, u²v) with exact adjoining sections, and a collapsed control net.

For n stations and m transverse controls, forming the net now needs one longitudinal basis, one factorization, O(n) scratch and O(nm) output before regularity checking. On the [six 33-station profiles](#the-transverse-projection-in-the-geometry-layer), comparing a separate solve per column with the shared solve gives identical basis knots and control points throughout. The number of longitudinal factorizations falls from 48–84 to one. In the shared build with optimization level 1, median time for the complete construction at shape 0.5 was 12.58 ms with separate solves and 11.51 ms with the shared solve. At shape 0.1 the respective times were 17.27 and 17.52 ms. These are five alternating measurements after one warm-up, including regularity, with other work running. They do not establish an end-to-end speedup.

**Checks on the delivered net.** The [section residual](../kernel/crates/geometry/src/blend_curvature/projection.rs) and [boundary rows](../kernel/crates/geometry/src/blend_surface/interpolation.rs) now use the same [contraction of the spline basis](../kernel/crates/geometry/src/nurbs_surface.rs) as a parameter line of the Surface. The position and longitudinal rate at any station have the same transverse basis. Extract both and apply the overlap check of the transverse fit to each pair of quintics, extending the two outer transitions to the ends of the fitted domain. This costs linear time in the width of the net with fixed scratch space. It checks the represented polynomials. Usable reach still needs a separate proof. A translation between two perpendicular planes tests stations, intervening sections and the same prescription displaced by 1 mm with and without a middle arc.

### A strip on the solver supports

[The builder](../kernel/crates/geometric-algorithms/src/blend_build/curvature.rs) now takes the rolling ball definition, the shape and the ordered interior stations that need distinct velocities. The caller supplies the spring ball size and the smooth intervals. The solver can begin at either end of the Edge. The fit, including a reverse march, always orders its stations in increasing u. An unresolved layout retains the station and the layout error. A failed position or motion proof retains the affected interval.

[Interpolation](../kernel/crates/geometry/src/blend_curvature/strip.rs) constructs a polynomial Surface and both support PCurves on the same longitudinal grid. Interior joints carry two rates on one positional row. At each joint, use the spring velocity in each support frame to select the incident smooth cell. A velocity that cannot resolve a unique side leaves the rate unresolved. The layout, its derivative and the interval calculation all use one shared Gauss rule. The contact images use the solver frames throughout refinement.

[The adaptive fit](../kernel/crates/geometric-algorithms/src/blend_build/curvature_fit.rs) checks the position and orientation against the moving prescription over every row and the contact on both solver supports, including each trial merge. The [row reader](../kernel/crates/geometry/src/nurbs_surface.rs) shares the cached Bernstein extraction with individual patches. Subdivision keeps the original row fixed. The proof stack holds one right station per pending depth, plus the active interval. The whole-strip check returns the common reach on each side and a bound on position. The [inverse proof](../kernel/crates/geometry/src/nurbs_inverse.rs) includes both continuations and the joins, with a single [box query buffer](../kernel/crates/numerics/src/box_tree.rs) reused for all patches.

The delivered spring uses the exact parameter line of the net. Convert the corresponding solver PCurve with the [existing frame transformation](../kernel/crates/geometric-algorithms/src/blend_build/frames.rs) over the retained part. Check the 3D Curve against both images and compare the normal and second fundamental form against the original support. A shortened portion retains the tangent lengths of the whole fitted row. This leaves the separate question of [scale at a shared section](#a-fixed-physical-scale-for-a-g2-join) open.

**Controls.** Translate a unit ball between two perpendicular planes and compare the whole strip, two halves and an extension from either end. The shared positional rows agree exactly. With varying chord width, a split at the middle of the guide on planes and on the two [quadratic graphs](#moving-sections-on-two-polynomial-supports) preserves the Surface within twice the fit allowance at the independent test points. A coarse fit on the oblique rim fails the curvature check at the first contact even though position passes.

**Changing a sphere frame.** Roll a unit ball between a sphere of radius 5 and the plane z = 3 over angles from −π/16 to π/16 at shape 0.5. Repeat with the pole tilted by 0.88 radian, so the solver changes the frame. The two fits each have six rows. The [moving check](../kernel/crates/geometric-algorithms/src/blend_build/curvature_tests/transverse/longitudinal/adaptive.rs) takes 56 and 32 accepted intervals with bounds of 8.821 × 10⁻⁷ and 9.145 × 10⁻⁷ mm. Both have normalized reach above 0.3111 and 0.3690 on the respective sides. Both pass from either starting station. A displaced net fails. Both contacts on the original supports pass over the whole interval and the middle half.

These checks produce a candidate strip and checked spring Curves. They do not establish which chart changes to request, the material side for arbitrary supports, a connected trimmed boundary or the result of sewing. The general construction remains outside the operation dispatch.

### Rolling centre and section rays

[The fitted strip](../kernel/crates/geometry/src/blend_curvature/strip.rs) now carries C(u), the path of the spring ball, on the same longitudinal grid as the Surface P and both spring PCurves. Interpolate the centres and their rates by the same C2 quintic rule, with zero winding on a closed course. The path uses polynomial pieces since a centre can be stationary. Each piece adds six vectors and one break, 152 bytes in double precision, and there is one more break at the end. Transfer position, velocity and acceleration at a held end with the other boundary data. At a shared section take the reference from the retained side.

The [moving comparison](../kernel/crates/geometry/src/blend_curvature/moving.rs) subtracts each stored centre polynomial from the offset centre at the nodes of the interval and encloses the difference by its values there and the sixth derivative of the centre. The centre error shares the section position budget and takes part in refinement and coarsening. Displacing the centres by the linear resolution while keeping the whole net and both springs unchanged fails that check. The eight saved loft picks retained all knots and controls and the 806 proof intervals per pick when including the centre.

For a point X in a section sector solve the three equations

    C(u) + t (P(u,v) − C(u)) = X,  t ≥ 0.

Use the actual v interval of the two springs for a sector. A positive signed distance (t − 1) |P − C| places the query beyond the band. The residual is checked in space. After removing the positive factor t from the transverse derivative, the determinant of the Jacobian is affine in t. Require a resolved frame with the same orientation at t and at 1. This excludes a fold between the query and the Surface. A query at the centre does not determine a ray. This is a local inverse, without a claim about a second solution elsewhere. A solve takes one first order evaluation of the Surface and centre per iterate. The controls include both continuations, a periodic seam, opposite rays and a reversal of centre travel creating a fold at t = 0.5.

**Choosing a seed.** On the four distinct loft Edges sample 41 stations, 11 places from spring to spring and t = 0.75, 1 and 1.25. With the middle of the whole strip as a seed, one of the 5412 solves failed at the left spring of the first station for t = 0.75. The same failure occurred in the second file with identical controls. Starting each solve at the projection of the query onto the actual band recovered all 5412 places and signed distances within 1.33 × 10⁻⁸ mm. The sector search now uses the projection for open and closed runs.

### Extending a fitted strip

A new chunk takes its transverse grid from its own exact sections. After fitting it, take the union of the interior knots with the adjoining strip and intersect the two valid transverse ranges. All interior knots are dyadic and lie between the springs. Clamping can therefore shorten only the two continued end polynomials. The [transverse fit](../kernel/crates/geometric-algorithms/src/blend_build/curvature_tests/transverse.rs) now stores one basis with the point rows from [the shared projection](../kernel/crates/geometry/src/fit.rs). This saves two copies of the knot vector per projected spline, including its copy for evaluation.

The [extension](../kernel/crates/geometry/src/blend_curvature/strip.rs) reads the old Surface at its clamped end. Take the outer row and the two support PCurve endpoints directly. Evaluating the basis again on the oblique rim changed the last bits of the position and broke the identity of the common row. Contract the old net with the first two longitudinal basis derivatives for the two further rows. Clamp and refine the three rows together by knot insertion, and apply the same change of basis to the new projected positions and rates. Hold the resulting value, rate and acceleration at the join in the [longitudinal solve](../kernel/crates/geometric-algorithms/src/blend_build/longitudinal.rs), for each column and each PCurve. Ordinary profiles now use the same end constraints and periodic winding. Their stored data are unchanged.

The old Surface remains intact, including the full length of its continuations. For fixed degree and m transverse controls on the refined basis, each change of basis costs O(m log m) with the current span searches and O(m) temporary space per row. Each new longitudinal fit takes O(mn) space and work for n stations after this transfer. There is no need to change the old interior. The inverse check uses a separate restricted and refined copy to compare the two sides over their common domain.

The [tests](../kernel/crates/geometric-algorithms/src/blend_build/curvature_tests/transverse/longitudinal/adaptive.rs) extend a middle chunk towards each end of the guide. Both size laws go from 1 to 1.5 mm over the same original selection. At each join compare the Bernstein controls of every derivative through total order two on each overlap, including the mixed partial. Check both support PCurves through order two. Check the contacts, inverse, moving position and orientation through the full extended interval. The rim also has the independent test of the side of departure.

| Input | Middle interval | Controls in left, middle and right pieces | Rows | Verified intervals | Position bound in mm |
|---|---|---|---:|---:|---:|
| Quadratic supports and guide, linear width, shape 0.5 | [−0.5, 0.5] | 51, 51, 51 | 8 | 16 | 4.51 × 10⁻⁷ |
| Oblique rim, linear radius, shape 0.3 | [π/8, π/4] | 69, 69, 75 | 29 | 60 | 9.91 × 10⁻⁷ |

Across the four joins the largest bounds on the position, first and second partial discrepancies in these coordinates are 3.51 × 10⁻¹⁴, 1.01 × 10⁻¹³ and 1.63 × 10⁻¹¹ respectively, including the rounding of the transferred data in the comparison. On the quadratic example the two extensions shorten opposite sides of the available transverse interval. On the rim the last piece needs two additional transverse knots. Starting its fit from the preceding grid produced 69 controls again. Taking the common refinement after the independent fit preserves both polynomial spaces.

This applies at an artificial division of a smooth interval. At a real change of derivatives, the [two one-sided rates](#fitting-across-changes-of-support-derivatives) still belong to separate strips. Those tests use complete chunks on one prescribed guide. Proving the original support domains at a change of chart remains a separate requirement.

#### Growing the band for an end cut

The [band builder](../kernel/crates/geometric-algorithms/src/blend_build/curvature.rs) uses the same chunk ends as the other profiles. The requested range decides how far to go. The Edge domain limits the proof. Integrate in increasing parameter order and restore the sign of travel from the original start when measuring the course before that start. Neither a change in the window nor the order of the two ends changes the definition of the size law.

The [joined Surface](../kernel/crates/geometry/src/blend_curvature/strip.rs) has one common rectangle. Its transverse extent can be smaller than that of the original Surface. Transfer every original row by the same clamping and knot insertion as the held jet. A trim that identifies nearby knot values by parameter resolution can leave two distinct representations of an endpoint and violate the exact inclusion required by spline refinement.

For adjacent intervals [a, b] and [b, c], the single new row at their junction is the quintic blossom at (a, b, b, b, c). From the fourth and fifth Bézier rows Q₃ and Q₄ on the first interval this gives Q₄ + (Q₄ − Q₃)(c − b)/(b − a). The two sides already agree through the second derivative. Keep the centre polynomials on their intervals and join the two pairs of bounded PCurves by the same quintic conversion. The combined net requires O(mn) storage. Its inverse is checked as a whole at once. The moving sections, the rolling centre and both contacts are proven row by row, on the net as it is used. The rows over the Edge carry these proofs from their fit, and a proof stays with its row through a change of the transverse basis. The rows of an extension owe them ([`ProvenRows`](../kernel/crates/geometry/src/blend_curvature/strip.rs)) until the sewing has told which of them carry a Face. A Face keeps the strip confined to its proven rows: the same polynomials, knots and parameters, whose data end with the last of these rows. Where a row under a Face finds no proof, the fillet is built again with every extension proven as it is fitted: then a row that fails is divided, and an extension that fails is left out, so that the band ends before it.

The [two extension orders](../kernel/crates/geometric-algorithms/src/blend_build/curvature_tests/transverse/longitudinal/adaptive.rs) use a radius from 1 to 2 mm on [−1, 1] and both first chunks. They give the same band to linear resolution and agree with the analytic course from 0.75 to 2.25 mm. On both extensions the inverse from the centre and the inverse along rays from the centre recover the original stations.

### The limit at the fading joint

The first refusal on F90 is a run-out on the curved joint between two earlier rounds. Their cylinders have radius R = 6 mm. In coordinates (X, Y, Z) = (−x − 24, z − 14, y − 24) the two equations are X² + Z² = R² and Y² + Z² = R². Both supports have the same normal at the pole (0, 0, R), corresponding to (−24, 30, 14) in the part.

The requested radius of 3 mm applies to the middle arc at the right angle. At shape 0.5 the spring ball has radius r = 4.248750208274 mm. Write a = R − r and s = √(1 − c²). On the equal offset branch from c = 1 to c = 0 the centre is a(c, c, s). The contacts (R c, a c, R s) and (a c, R c, R s) have separation √2 r c. Their normals (c, 0, s) and (0, c, s) turn through θ = acos(s²).

On either cylinder the squared projection of the transverse tangent onto the meridian is s²/(1 + s²). The spring normal curvature towards the centre tends to k = 1/(2R). For a small turn, each transition has leading length θ/(2(κ + k)) and the middle arc has length θ/(2κ). The total has leading length r θ. Thus the middle curvature κ tends to the positive root of 1/(κ + k) + 1/(2κ) = r, or 0.302166622 mm⁻¹.

For c = 2⁻ʲ and j from 0 to 17 the section solves in both directions. At j = 17 the contacts are 0.00004584 mm apart. Each transition measures 0.00001399 mm and the middle measures 0.00001785 mm. One more halving predicts a transition of 0.00000700 mm, below linear resolution. Both orders give `NoLayout` there. The [regression test](../kernel/crates/geometric-algorithms/src/blend_build/curvature_tests.rs) checks the section on both sides of the resolution limit, the limiting middle curvature and the directional curvatures of the two cylinders at the pole.

The transverse measurement alone misses a geometric obstruction. In the common XY tangent plane the two curvature forms towards the centres are diag(1/R, 0) and diag(0, 1/R). Along X alone a single regular G2 endpoint would need curvature both 1/R and zero. Tightening the section tolerance cannot resolve this. The [rule of the run-out](fillet-profiles.md#6-the-section-where-the-blend-runs-out) therefore asks the curvature along the open contacts and only the common tangent plane at the point itself. The band closes in such a point with a [closing row](#the-closing-row), on which no curvature is claimed.

### Bounding a change of basis at an end cut

An end cut can require several successive enlargements. The [comparison on the original rows](../kernel/crates/geometry/src/blend_curvature/moving.rs) now keeps a lower bound f for the component of the fitted transverse derivative along the prescribed unit tangent. For every enclosed reference direction d in the Bernstein hull, take the lower bound on d · Pᵥ divided by an upper bound on |d|. Positivity is required before division. A common lower bound holds for every convex combination by the triangle inequality. The bound is in model units per unit of normalized v.

During [joining](../kernel/crates/geometry/src/blend_curvature/strip.rs), compare the original and the final extracted polynomials over every retained patch. The u intervals stay fixed. For each of the six u controls, enclose the differences of the two transverse polynomials and their first derivatives on the common v interval. The nonnegative u basis functions sum to one. The largest of the six bounds therefore suffices for the entire rectangle. With changes at most δ in position and ε in transverse derivative, the original error e becomes at most e + δ and the projected component remains at least f − ε. The rolling centre retains the original coefficients. Intersect the two proven transverse reaches. A missing comparison, exhausted position budget or unresolved forward motion requires checking the joined rows against their moving sections again. The inverse and both contacts are checked on the actual joined Surface throughout.

For fixed degree this transfer costs one pass through the patches with fixed stack storage, independent of how many subdivisions the moving comparison required. The extension tests check both ends against a full independent comparison, including the case with new transverse knots.

### A moving reference over the whole strip

The [adaptive tests](../kernel/crates/geometric-algorithms/src/blend_build/curvature_tests/transverse/longitudinal/adaptive.rs) now check the fitted patches against the continuously moving section on the oblique cylinder. The support normals, curvature of the trace, lengths, joint locations and the shape of the section in space all move. The [reference calculation](../kernel/crates/geometry/src/blend_curvature/moving.rs) uses a [reduced cylinder model](../kernel/crates/geometry/src/blend_curvature/moving/rim.rs) as an independent control for the smooth support calculation. The check applies to trial fits and to the final result. Refining a proof interval leaves all of the fitted data unchanged.

**Identify the reference along u.** The unknowns are the polar angle of the ball on the cylinder, the section turn, both transition lengths and the middle curvature. The two offsets fix the centre for a given polar angle and ball radius. Its displacement from the Edge must be normal to the Edge. The cosine of the turn equals the dot product of the two outward normals. The remaining three equations close the two transitions on a common circle with the prescribed share of the turn. For chord width w, use r = w / √(2 − 2 cos θ) in those same equations. For a varying size, bound the arc length along the ellipse and the total length by integrating its speed. Taylor expansion of the primitive around the middle of each subinterval encloses the remainder at both ends. Evaluate the original size polynomial on the resulting fraction of travel.

Fit a quintic predictor through the station values and rates at the ends and middle of the proof interval. The sampled solves only guide that prediction. The [chart supplies the one-sided slopes](#fitting-against-the-moving-reference). The residual of the equations at the predictor is evaluated at the [twelve Chebyshev nodes](../kernel/crates/numerics/src/quintic_nodes.rs) of the interval and enclosed over all of it by their values: a quintic rises at most 1/cos(5π/24) ≈ 1.2605 times above its largest value at those nodes, and the sixth derivative, enclosed over the full interval by the [interval calculation](../kernel/crates/numerics/src/jet.rs), bounds the distance of the residual from its interpolating quintic by |f⁽⁶⁾| h⁶ / 23040 for an interval of width h. A Taylor expansion about the middle would carry the ranges of all six derivatives over the whole interval into the bound instead; their dependence on each other is lost, and the bound grows with the width of the interval long before the remainder does. Bound the Jacobian on the entire box of candidate corrections. The [contraction test](../kernel/crates/numerics/src/solve.rs) proves that each section has a unique solution in its box and bounds the correction. At a shared station both solutions lie inside the same smaller box, which both uniqueness boxes contain. This identifies the branch across subdivisions.

**Compare the two moving polynomials.** At each u the true correction is a point in the certified box. The comparison takes the section at the same twelve nodes, a point in u each, and the sixth derivative of the difference over the interval for the remainder. At a node the difference is the comparison of two fixed polynomials, so the bound over the interval is that of the nodes, times the same rise, plus the remainder. This gives bounds for positions and transverse tangents without assigning a derivative to the correction. Use the original transition integrals for their chords. The layout equations give the chord of the middle directly from its remaining turn δ and curvature κ. Its length is 2 sin(δ/2) / κ and its direction bisects the two end tangents. Computing all controls relative to the first point keeps these differences resolved even where the joint positions themselves are closer than their separate uncertainty.

Where the places v that the piece and the patch share over the interval stay within one width of the piece from each other, the comparison runs at fixed places: at each node, the parameter line of the patch and the piece over the shared places, both blossomed with one radius carried along ([`blossoms_around`](../kernel/crates/geometry/src/bernstein.rs)). Along a fixed place the patch is a quintic in u and adds nothing to the sixth derivative; that of the piece is bounded at a fixed place by its local coordinate moving with the piece, over quarters of the shared places. A piece that moves farther than its width falls back to the common coordinate:

Let t and s be the local parameters of the moving piece and the fixed fitted patch at the same normalized place v. Write v = a + h t = b + k s. On each overlap use q = t + s. Then t = (k q + b − a) / (h + k) and s = (h q + a − b) / (h + k). The denominator stays resolved as the middle piece shrinks. Enclose all possible q on the overlap, including a possible point overlap. Express both polynomials in this one coordinate by their blossoms. Bound each difference of corresponding coefficients over u before taking its norm. The convex hull of these differences bounds the error everywhere on the overlap. Bound forward motion separately by positive dot products between the reference derivative controls on the possible overlap and the enclosure of the fitted transverse derivative.

The outer polynomials are compared on the entire fitted row. The continuation available for use is bounded separately on each side by the lesser of the fitted extent and the moving transition's permitted fraction of the full section. The minimum over sampled stations alone can overstate this reach. The [independent checks on the fitted rectangles](#fitting-across-changes-of-support-derivatives) also cover support departure and regularity.

**Scope.** The reference uses the prescribed transition quadrature and the represented geometry, including the extracted polynomial patches. The proof compares the fitted Surface with that definition. It does not bound quadrature error against a different analytic transition or describe every solution outside the verified neighbourhood. Extending it to the [six unsupported parts](#measurements-on-the-six-files) requires the offset and normal curvature equations of their actual supports, including the one-sided limits at joints. The [changes of tangent plane on the mouse](#separating-projection-error-from-a-change-of-tangent-plane) remain a separate obstacle. The production operation still refuses these unsupported general G2 Surfaces.

#### Measurements on moving sections

On the cylinder of radius 5 mm with the plane tilted by 0.35 rad, the open tests cover half a turn. Both closed tests cover a full turn. The constant spring radius is 1.5 mm. Every variable law runs from 1 to 1.5 mm. The tolerance on position is 10⁻⁶ mm. Bounds on position are rounded up and usable reaches down. A reach of 1 in v is half the band width in the normalized section parameter.

| Size law | Shape | Fitted rows | Proof intervals | Position bound in mm | Reach on cylinder | Reach on plane |
|---|---:|---:|---:|---:|---:|---:|
| Constant radius | 0.1 | 24 | 48 | 9.94e−7 | 0.09090 | 0.08810 |
| Constant radius | 0.5 | 24 | 55 | 9.34e−7 | 0.33332 | 0.32626 |
| Constant radius, closed | 0.5 | 32 | 108 | 9.73e−7 | 0.33330 | 0.32626 |
| Closed, reversed and seam moved | 0.5 | 32 | 108 | 9.73e−7 | 0.33330 | 0.32626 |
| Constant radius | 1 − 10⁻¹⁰ | 24 | 64 | 5.87e−7 | 0.49998 | 0.49086 |
| Constant radius | 1 − 2 · 10⁻¹² | 24 | 64 | 4.18e−7 | 0.49998 | 0.49086 |
| Linear radius | 0.3 | 23 | 61 | 8.46e−7 | 0.23076 | 0.22607 |
| Linear radius | 1 | 22 | 63 | 4.51e−7 | 0.49999 | 0.49248 |
| Linear width | 0.3 | 21 | 45 | 9.88e−7 | 0.23076 | 0.22744 |
| Smooth width | 0.3 | 22 | 60 | 8.71e−7 | 0.23076 | 0.22746 |

In the second closed test the direction of the Edge and the order of the supports both reverse. The angular origin on the cylinder moves by a quarter turn. Compare with the original supports using the original frames on the interval [−2π, 0]. Negate both patch parameters and reverse both rows and columns of the original fitted patches. This identification is exact for the stored knots and controls. The fit in the altered frame passes the same position, direction and reach checks against the physical reference.

A negative control translates every section in the first fitted row by 10 d t²(1 − t)²(2t − 1) along Z, with t the local longitudinal parameter. The translation vanishes at both ends and the midpoint. Both end velocities are unchanged. At t = 1/4 the displacement is 45 d / 256 in magnitude. Choosing d for four fit tolerances there leaves a true error of at least three tolerances by the triangle inequality. Every check returns a finite bound above tolerance on the interval containing that place.

Each proof interval uses a fixed number of length integrals, five-variable solves and layout evaluations. The comparison visits at most three reference pieces per patch. It uses fixed degree polynomials and fixed order derivatives. The tests hold one row of patches and a subdivision stack proportional to the depth. The work is proportional to the number of transverse spans times the number of intervals attempted. The retained net, the number of its controls and the production storage remain unchanged.

#### Cost of the moving check

A CPU profile of the periodic test attributed 65% of its samples to [Bernstein reparameterization](../kernel/crates/geometry/src/bernstein.rs) of the moving polynomials. To compute all degree n coefficients on [a, b], keep the successive de Casteljau rows at a. With k + 1 entries left, evaluate the remaining k arguments at b to get coefficient k. Advance the row once at a and store the result for k in the freed slot. This retains the exact order of operations along every blossom. The number of affine interpolations falls from n(n + 1)²/2 to n(n + 1)(n + 5)/6, or from 90 to 50 at degree five. The output array holds the row, so no additional workspace is required. A test compares each result with the independently evaluated blossom at every supported degree.

Across the ten strips, 248 longitudinal rows took 676 accepted proof intervals. All positions, reaches and interval counts reported by the two builds agree exactly. With one test thread at optimization level 1, the time inside the moving checks fell from 62.64 to 42.45 seconds. Including the fits and all other assertions the elapsed time fell from 92.15 to 71.69 seconds. Peak resident memory of the test process was 21.82 and 21.86 MiB respectively. These are individual runs during a workspace build. They include the negative controls. The measurements characterize the verification prototype and cannot predict the cost of a production Fillet.

### Moving sections on two polynomial supports

The [polynomial reference](../kernel/crates/geometry/src/blend_curvature/moving/charts/polynomial.rs) removes the restriction to a cylinder and a plane in the preceding experiment. It takes two regular polynomial patches in the UV frames of the supports and a polynomial guide. Each chart must describe the entire part being checked, including any continuation used there. The four spring coordinates are independent unknowns. The other four unknowns are the turn θ, two transition lengths and middle curvature.

With P and Q on the supports and unit normals n and m towards the ball, require P + r n = Q + r m = C. The centre satisfies (C − E) · E′ = 0 for guide E. The turn satisfies cos θ = n · m on the positive branch below π. For a prescribed width w substitute r = w / √(2 − 2 cos θ). Evaluate the normal curvatures towards the centre on the two trace tangents. At P the tangent is ±(m − n cos θ) / sin θ. Interchange the normals at Q. Evaluate the full second form from the [contact check](../kernel/crates/geometry/src/surface_curve/contact.rs), including the mixed term, on these directions. The three layout equations close the eight-variable system. The first six derivatives of the predictor residual use the same expressions as the interval Jacobian. Bounds on the two partial speeds of each chart scale its UV corrections. The [reduced cylinder system](#a-moving-reference-over-the-whole-strip) eliminates three coordinates and uses the same contraction, moving pieces and error comparisons.

The [tests](../kernel/crates/geometric-algorithms/src/blend_build/curvature_tests/transverse/longitudinal/adaptive.rs) use E(u) = (u, h u², −h u²) on [−1, 1]. The first patch adds (0, k(v² + uv), v) to E and the second adds (0, v, k(v² + 2uv)). Both use coordinates in [−4, 4]. Lengths are in mm. Each fit uses shape 0.5. The width increases linearly with measured Edge travel from 1 to 1.5 mm. The plane control uses a constant radius of 1.5 mm.

| h | k | Rows | Verified intervals | Position bound in mm | Reach A / B |
|---:|---:|---:|---:|---:|---:|
| 0 | 0 | 1 | 1 | 3.38 × 10⁻⁷ | 0.3333 / 0.3333 |
| 0 | 1/32 | 4 | 16 | 3.85 × 10⁻⁷ | 0.3466 / 0.3118 |
| 1/16 | 1/32 | 6 | 16 | 4.17 × 10⁻⁷ | 0.3479 / 0.3117 |

Both spring checks and the inverse check pass on each fitted strip. All three comparisons detect the same deliberate displacement between sampled stations as on the cylinder. The first ten strips retain the 676 verified intervals and the largest bound remains below 9.94 × 10⁻⁷ mm. Before centring the polynomials, in one run at optimization level 1 on one test thread, the comparisons took 41.34 seconds for those ten and 1.61 seconds for the three new ones, including their negative controls. The 13 fits and checks together used 22.8 MiB peak resident memory.

Form and store the six mixed derivative nets once per support. For positive degrees p and q, preparation of the centred coefficients takes O(pq(p² + q²)) operations and O(pq) storage. Each evaluation takes O(pq) operations for fixed derivative order. The guide adds cubic setup and linear evaluation cost in its degree. The proof concerns the represented polynomials. A change of chart still requires establishing the incident limits, parameter intervals and any discrepancy between the extracted data and the original Surface. No conclusion about a trimmed Body follows from these controls alone.

#### First polynomial Edges in the saved parts

Apply the comparison to the [first unsupported Edge](#measurements-on-the-six-files) of each part. In four files the guide and the two supports there are polynomial on known intervals. Extract each quintic of the earlier Fillet on the F4 and F3 profiles with the corresponding linear extrusion. Express the plane as a bilinear patch. The mouse uses a straight Edge and two biquintic patches of its free-form top. Keep the original frames and the prescribed layouts. The arc solver supplies the ball stations as in the other measurements. The checked Surface is the fitted G2 net.

One smooth Edge in the mouse spans a change of polynomial at coordinate 0.5 of the top. On that Edge the measured crossing is at u = 30.99999900156 mm with coordinate velocity −0.017545/mm. Continuing the polynomial from the middle station over the entire Edge left the start unresolved. Splitting at the crossing gives two complete interval checks. The absence of a jump in the required derivatives allows a smooth join. It does not imply a single polynomial.

| Input | Rows | Initial intervals | Centred intervals | Centred position bound in mm | Reach A / B |
|---|---:|---:|---:|---:|---:|
| F4 second round, each of two files | 8 + 6 + 8 | 1243 | 56 | 7.25 × 10⁻⁷ | 0.3749 / 0.3749 |
| F5 mouse | 4 + 4 | 64 | 16 | 4.15 × 10⁻⁷ | 0.2853 / 0.3616 |
| F3 step | 9 + 10 + 9 | 1984 | 58 | 8.91 × 10⁻⁷ | 0.3333 / 0.3333 |

The two columns count accepted subintervals of the same fitted rows. Evaluating each Bernstein polynomial with an interval argument repeats uncertain factors t and 1 − t even on a translated plane. Instead, form the coefficients in powers of t − 1/2 once. Coefficient k is the value of the k-th derivative at 1/2 divided by k factorial. Use outward rounding throughout. Apply the same conversion along both axes and use Horner evaluation for each moving argument. The fit, input controls, allowance and subdivision criterion stay fixed. The resulting bounds can be larger because they cover longer intervals. All are below 10⁻⁶ mm. The independent [basis test](../kernel/crates/geometry/src/blend_curvature/moving/charts/polynomial.rs) checks values and slopes from degree zero through 21, including both continuations.

The input comes from a diagnostic build. Each interval check uses the represented chart and its polynomial continuation, with the station solve identifying the branch. This does not certify the extraction error against the original Surfaces or locate every chart crossing of the underlying exact solution. The two guided lofts use a Curve on a Surface and two moving guide maps. Neither input admits this direct polynomial comparison. The [other Edges](#moving-checks-across-the-six-files), the [changes of tangent plane on the mouse](#separating-projection-error-from-a-change-of-tangent-plane), trimming and later features require separate checks.

#### Remainder across a C2 support joint

Use the [highest finite common remainder order](../kernel/crates/geometry/src/approximation.rs) of the entire rectangle for all six partials of one support. At order k the expansion for a partial of order j stops at degree k − j − 1 and uses the mixed partial bounds of order k in the remaining terms. Signed enclosures and length bounds apply together. On a smooth chart k can be four. Across a C2 joint third derivative bounds still control the variation of each second derivative. With k = 3 its remainder is linear in the offset. No bound on a fourth derivative across a jump is required.

For the comparison at a fixed station, each actual partial at the unknown coordinates belongs to the corresponding family of polynomials. Hold the remainder coefficients fixed in that family while bounding the deviation about the midpoint. The enclosure covers every choice of those coefficients. It does not differentiate the physical curvature rate through a jump. For the Jacobian of the section equations, differentiating the family in a support coordinate gives the enclosure of the next partial. At a join the same bounds include both incident limits, hence their integral along a segment crossing the joint. The regularity, uniqueness and position tests still apply on the complete proof interval. A lower order may require subdivision.

This argument concerns position and the rolling centre. It does not impose a common velocity on two incident fits or decide the tangent agreement of their shared Curve.

#### Moving sections on the guided lofts

On the first Edge of F37, both supports are guided lofts. The Edge itself follows a straight PCurve on a guided loft. Keep the two [measured crossings](#fitting-across-changes-of-support-derivatives) and the 1 + 18 + 1 fitted rows. Use the same eight equations and the same fit allowance as for the polynomial supports. The following measurements use a separate diagnostic build.

**Enclosing the moving supports.** Centre a local expansion at the solved spring coordinates of the middle station. For each of S, Sᵤ, Sᵥ, Sᵤᵤ, Sᵤᵥ and Sᵥᵥ, take the terms through total derivative order three of S at that point. For every remaining term of total order four use the signed enclosure of that mixed derivative over the whole rectangle. For example, the remainder for Sᵥᵥ is bounded by the ranges of Sᵤᵤᵥᵥ Δu²/2 + Sᵤᵥᵥᵥ Δu Δv + Sᵥᵥᵥᵥ Δv²/2. Use the same construction for the position and tangent of the Edge. For a fixed argument each remainder belongs to the family obtained with constant coefficients from those ranges. The comparison can bound the family without estimating a sixth derivative of the Surface. Differentiating the expansion once with respect to a spring parameter gives an enclosure of the corresponding partial by the same Taylor formula one order lower.

Use the sum of the excursions of the two ends from the middle plus two linear resolutions in each coordinate, scaled by the local partial speed, as the proposed half-width. Test that the entire argument including the correction box fits. As in the [Surface derivative contract](../kernel/crates/geometry/src/eval.rs), the calculation takes evaluations at a point as given. The diagnostic uses rounded station coordinates and proposed box limits. A production proof needs outward rounding of the limits and the actual parameter domain of every input, including both one-sided limits at any change of chart.

**Where precision is lost.** The [guided loft](../kernel/crates/geometry/src/guided_loft_surface.rs) forms the motion from a guide Curve composed with the parameter map of its chain and the run interpolated through the sections. For the fourth derivative of that composition the existing enclosure gives every component both signs of a length bound. Instead carry signed ranges through both compositions. Use the [Curve enclosures](../kernel/crates/geometry/src/curve.rs), the extrema of each derivative of the fractional linear chain map at its ends and the Bernstein derivative hulls of the run. For the Edge, contract the corresponding fourth partials with its constant PCurve velocity.

Compare intervals centred on each of the 20 row midpoints, starting with the entire row and halving the length around the same point. Count halvings to the first passing interval. These are measurements of sensitivity, not a check of the uncovered remainder of each row.

| Fourth order information on the supports | Fourth order information on the Edge | Halvings across the 20 centres |
|---|---|---:|
| Symmetric | Length bound | 7–9 |
| Symmetric | Signed partials | 7–9 |
| Signed through both compositions | Length bound | 5–7 |
| Signed through both compositions | Signed partials | 5–6 |

Changing only the Edge leaves the count unchanged at every centre. The position error depends directly on the second form through the layout. Its uncertainty loses only two powers of the interval width from a fourth derivative bound.

**The two apparent breaks.** Each file has just two loft sections, at 0 and 80. The weights have degree one. Their second derivatives are zero, so the [extension](../kernel/crates/geometry/src/nurbs.rs) continues the same affine functions. Each of the four guides consists of a single circular arc, with its angle affine in the same parameter. The map stays regular on the tested boxes. The two support parameters therefore pass through the section nodes without a jump in the first three partials. At the time of this experiment the general smoothness test withheld a fourth derivative enclosure on a box straddling a node, as it must where a third derivative can jump. For this independent comparison only, cut the box at each node and take the hull of the one-sided fourth partials. Combining one-sided bounds requires proof of continuity. Splitting the guide interval at a reported knot alone leaves the correction box straddling it.

**Whole rows.** On the first Edge of each loft, subdivide the proof at most nine times per row. With the original symmetric highest derivatives, 6406 accepted intervals cover 79.98283314 of the 80 guide units. Signed ranges on both participants and on the Edge reduce that to 816 intervals for the same coverage. Four intervals adjoining the two nodes remain unresolved. With the one-sided hulls, 802 intervals cover the full 80 units in each file. The largest position bound is below 9.997 × 10⁻⁷ mm. No allowance or fitted row changed.

These subdivision counts precede the [change to the predictor slopes](#fitting-against-the-moving-reference). The input features through F37 are identical in the two files. Repeating the measurement on each of the four picks separately on this common input gives 20 rows and 802 intervals per Edge, with the same upper threshold. This measures the local rolling solution for each pick. The selection as a whole, its trim and the subsequent Chamfer remain unchecked by this experiment. The existing [spring, inverse and join measurements](#all-general-edges-reached-on-the-first-pass) use the fitted patches directly and are independent of this comparison.

The additional work per attempted interval consists of bounding the derivatives of both supports and of the Edge and evaluating six fixed-order expansions per support at each iteration of the moving check. Cost remains proportional to the number of attempted intervals times the number of transverse spans for the overlap comparisons. The signed compositions and the treatment of the nodes were measured in isolation. The [implementation on the stored geometry](#smooth-support-enclosures-on-the-original-geometry) below now makes these checks in the geometry layer. The general G2 Surface remains unavailable in production.

#### Material on the reconstructed loft

The [guided loft](../kernel/crates/geometry/src/guided_loft_surface.rs) in F37 has a square at each end. Four arcs run between the side midpoints. The loft keeps the identity map and linearly interpolates the moves of adjacent guides. At a fixed axial coordinate X, write Y and Z for the two distances from the centre lines, reflected into the quadrant of the selected Edge. All dimensions below are in mm.

Use the symmetric reconstruction with half side H = 64.06975856544602, arc centre coordinate C = 127.51264626731168 and radius 75. Put Q = 75² − (X − 40)² and g = C − √Q. On the first support the moved half side runs from (Y, Z) = (g, 0) to ((H + g)/2, (H + g)/2). Its inside satisfies

    (Y − g)(H + g) − (H − g)Z ≤ 0.

Write K = 2C + H − Y − Z and P = CK − C² + Q − H(Y − Z). The left hand side above is K√Q − P. All three of K, Q and P are positive over the tested patches at the two test levels. The sign is therefore the sign of K²Q − P². This gives a quartic in the three coordinates. Exchange Y and Z for the second support.

Use the actual G2 fit in the diagnostic build. Split its outer spans at the springs. On a biquintic patch, substituting the position into the quartic gives degree at most 20 in each parameter. Form its 441 coefficients by [Bernstein products](../kernel/crates/numerics/src/bernstein.rs) with outward rounding. Substitute Y displaced by ±10⁻⁶ mm to test the two sides of the first graph, and similarly Z on the second. This tolerance is along the coordinate of the graph. Use the same [departure check](#fitting-across-changes-of-support-derivatives) as on the oblique cylinder. Reject the wrong side of the tolerance strip everywhere, prove one exit on each side of the spring, and exclude a return on the remaining rectangles.

All four Edges on the common input pass the material comparison on both supports, including the continuations. Each has 600 rectangles after cutting at the springs. The normal cone also resolves a direction on every original patch. This independent reconstruction ignores small asymmetries of the actual guides. For example, the X coordinates of the arc centres are about 40.000000000606 and g at the ends differs from H by about 3.82 × 10⁻¹⁰ mm. The measurement does not bound the combined error of the reconstruction and extraction against the stored supports. It supplies no rule for fitting a general loft to a quartic.

#### Smooth support enclosures on the original geometry

When the full correction rectangle lies in one polynomial patch with zero certified displacement, evaluate that polynomial and its partials directly on the rectangle. Both the exact patch and the Taylor enclosure use the same physical levers and clipping test. On a bilinear saddle the two charts enclose the same point, normal, curvature form and first derivatives with either orientation. A chart across a C2 joint can use third derivative bounds on the two open intervals to enclose the continuous Hessian even when the third derivatives jump.

The [smooth comparison](../kernel/crates/geometry/src/blend_curvature/moving/charts/smooth.rs) now uses the original Edge and supports. A line, a circle or ellipse, one polynomial piece of a Curve, a cylinder, a cone, a sphere, a torus and an extrusion of such a profile are evaluated in [closed form](../kernel/crates/geometry/src/blend_curvature/moving/charts/closed.rs): their jets carry every derivative order at the point, so a value at a node is the point itself and not the spread of a remainder over the rectangle. The others are enclosed as follows. It shares the offset equations, predictor, correction and comparison with the polynomial experiment. Construct outward bounds for the spring rectangles. Require the rectangles to lie in the domain, use the highest finite common remainder order on each support and recheck containment after including the whole correction. The actual highest derivatives narrow the symmetric bounds wherever signed enclosures are available. The [chain map](../kernel/crates/geometry/src/curve_chain.rs) and [loft run](../kernel/crates/geometry/src/guided_loft_surface.rs) now compose signed derivatives, including the alternating signs in the derivatives of a fractional linear map. A [Curve on a Surface](../kernel/crates/geometry/src/surface_curve.rs) contracts the fourth partials with the derivatives of the actual PCurve. Both linear and curved PCurves are covered.

For a varying size the length integral takes each smooth interval of the guide separately. Divide the target for the width of the integral enclosure equally among the initial intervals, then in half at each bisection. The target controls effort. The proof uses the actual interval for the length. On the parabolic guide a fixed number of divisions had left a length uncertainty too large to certify a row even as its width approached zero.

**Which knots matter.** The [hodograph bounds](../kernel/crates/geometry/src/nurbs.rs) for derivative k can control the preceding derivative when every join between the pieces has first possible jump of order at least k. Use the same nonempty pieces as the enclosure, including a crossed periodic seam. At a knot of multiplicity m and degree p the order is p + 1 − m. At a C2 extension the order is three. For a polynomial of degree one the second derivative vanishes identically and its extension continues the same affine function. A rational denominator removes that guarantee. The [joint walk](../kernel/crates/geometry/src/nurbs_axis.rs) uses a binary search and visits just the crossed knots without allocating a list. A true C2 join still prevents a single fourth-order enclosure.

The [Surface bounds](../kernel/crates/geometry/src/nurbs_surface.rs) now use the same test as the Curve in each direction. Where all third partials are continuous, the componentwise maximum of the fourth derivative bounds on the pieces controls the variation of the third across the rectangle. The [checks on quintics](../kernel/crates/geometry/src/nurbs_surface_tests.rs) compare with the two pieces separately through a simple, double and triple knot in both directions. A periodic cubic tests a seam in the interior and at both ends of a range. A knot at the end contributes just the derivative from the retained side.

The tighter bounds also affect the intersection search inside Knit. Switch just this test back to requiring a single piece, holding all other source and compilation options fixed. In `021502`, Knit 3 now isolates 592 intervals instead of 308 and takes 138 root steps instead of 281. In `205808`, Knit 1 takes 112 projections instead of 316, 56 root steps instead of 276 and 465 Newton steps instead of 1113. Restoring the single-piece test restores all these counts. On both solids the two builds agree exactly in the recorded topology counts, volume, area and centroid. The named part snapshots reflect the new work. The expected geometry in both tests is unchanged.

The [tests](../kernel/crates/geometric-algorithms/src/blend_build/curvature_tests/transverse/longitudinal/adaptive.rs) use exactly the same fitted rows for the two comparisons within each row of the table. The other comparison uses a reduced system for the cylinder or an exact polynomial chart. Every test checks the two springs and inversion on the fit. An independent perturbation between the station samples has to be detected.

| Geometry | Fitted rows | Other proof intervals | Original geometry intervals | Upper position bound on original geometry in mm |
|---|---:|---:|---:|---:|
| Oblique cylinder, constant radius | 24 | 55 | 374 | 9.96 × 10⁻⁷ |
| Planes, constant radius | 1 | 1 | 1 | 3.38 × 10⁻⁷ |
| Quadratic walls, straight guide, linear width | 4 | 16 | 16 | 3.85 × 10⁻⁷ |
| Quadratic walls, parabolic guide, linear width | 6 | 16 | 17 | 9.65 × 10⁻⁷ |
| Cylinder and rotating planar loft, full interval | 12 | — | 1302 | 9.98 × 10⁻⁷ |
| Two [curved loft walls](../kernel/crates/geometric-algorithms/src/blend_build/curvature_tests/transverse/longitudinal/adaptive/loft.rs), full interval | 18 | — | 454 | 9.78 × 10⁻⁷ |

The last test uses H = 64, C = 139 and radius 85 mm in the [independent wall construction](#material-on-the-reconstructed-loft). Both springs start before the first section and end beyond the last section. The same fit crosses both nodes without a split. The quartic test checks the two sides over each complete patch including the continuations. The normalized usable reach on each side exceeds 0.33333326.

In the optimized test build the final comparisons took about 19 s on the oblique cylinder against 2.25 s with the reduced equations, 46 s on the rotating planar loft and 32 s on the two curved walls. Each attempt adds two local expansions of fixed order and an enclosure of the Edge to the comparison over the transverse spans. A varying size also needs subdivisions for the length. The measurements include the negative control. Run `cargo test -p pm-geometric-algorithms --lib longitudinal::adaptive -- --nocapture --test-threads=1` from the kernel directory. This is still a prototype. Whole-strip agreement leaves the material and continuity of the eventual trimmed Body to be established.

#### Departure on a support graph

A [second material check](../kernel/crates/geometric-algorithms/src/departure.rs) uses the fitted Surface P and the original support S. Give the check a rectangular chart on S and a unit direction e toward its exterior. The measured height g is the displacement along e. Compare it to a tolerance along e, as in the quartic test. This is a signed test relative to the given chart. A search for other sheets outside that chart is separate.

**One chart for each row.** The [graph in the geometry layer](../kernel/crates/geometry/src/surface_graph.rs) supplies the signed height over a rectangle, both partial derivatives of the height and the heights on its two boundary lines of constant v. Require the determinant of [A B e] to exclude zero for the independent boxes A and B of the first partials over the whole rectangle. Narrow the boxes by taking the hull of the partials over successively finer grids. The same inverse then bounds the solution with A and B equal to the mean partials over any straight segment in the chart. Thus no two points of the chart project to the same point along e. A determinant checked just on each small box would leave chords between boxes untested.

The [strip check](../kernel/crates/geometric-algorithms/src/blend_build/curvature_fit.rs) takes the spring PCurve in the solver frame. Use the signed normal at the middle of the row for e. On the retained part of each row take the first two rows of the inverse of [Sᵤ Sᵥ e] at the spring. Grow the spring box by the travel along a row, first following the spring in its own coordinates and then traversing the band. For either such row d the first contribution is the span of that spring coordinate. The second is the sum over patches of their transverse widths times an upper bound on |d · Pᵥ|. Add |d| times the sum of the position tolerance and the spatial search budget. This covers the nominal spring gap and the distance used to separate the rest of the wall in the linear frame. This estimate only proposes a chart. The determinant and lift checks must prove that it works. Compute the hulls after applying one fixed matrix C to the columns, chosen as the inverse of the frame at the middle of the chart. The determinant test on C [A B e] certifies both factors even with rounding in the choice of C. This keeps the test meaningful as a curved wall turns relative to the world axes.

Check the remainder of the support in the caller's search rectangle using [the existing enclosure trees](../kernel/crates/geometric-algorithms/src/enclosed_surface.rs). A support rectangle can be removed from this search if the entire rectangle fits in the chart after translation by whole periods. Round the translation outwards. Require separation by more than the tolerance from everything left. Keep the support tree between rows and release each row tree on completion. The [returning wall](../kernel/crates/geometric-algorithms/src/blend_build/curvature_tests/transverse/longitudinal/adaptive/graph.rs) passes with the adjacent support alone. Continuing the very same Surface around a bend brings another part across the strip and the check fails. The two end heights about the returning plane have opposite signs.

**A lift on each rectangle.** Let w be an affine predictor for the lift of P to S, from a solution for the middle point and its rates. Form D = P − S(w) with [the difference of the two Taylor expansions](../kernel/crates/geometry/src/ribbon.rs). In the equation

    D = A δ₁ + B δ₂ + e g

take A and B to be the mean partials from w to w + δ. Solve by interval determinants. Check that w and the entire enclosure for w + λδ, 0 ≤ λ ≤ 1, stay in the interior of the chart. To see existence, lift the path S(w) + λD from λ = 0. Its correction at any λ satisfies the same equation with right hand side λD. The inverse is regular everywhere and the enclosure keeps the path away from the boundary. It therefore continues to 1. Repeat the bounds using the restricted chart containing w and its corrections.

Subtract the estimated middle height h along e from D and solve for g − h. The chart correction is unchanged since the last column of the frame is e. Without this subtraction even vanishingly small cells on a tilted rim could fail the containment check. Project the Taylor coefficients of the displacement and its derivatives onto the interval normal before bounding them over the cell. The remainder is bounded by the norm of the normal times the original remainder. Taking three separate coordinate hulls before the projection loses cancellation even on a tilted plane.

**One exit.** Project the derivative across the strip onto the final normal and divide by its dot product with e. For the numerator use Dₜ − S″[δ,wₜ] with the second derivatives enclosed over the segment. This differs from Pₜ by a vector tangent to S at w + δ. In the direction of departure prove that the oriented height stays above −τ, starts below τ and finishes above τ. Where the interval contains τ require a strictly positive derivative. This proves a unique exit by continuity, without a lower bound on slope at the spring itself. Bisect the longer physical side of an unresolved rectangle. Near an end that runs out a path may end inside the zone ([beside a run-out](#beside-a-run-out)).

An independent plane against a cylinder checks the enclosed heights and slopes in both projection directions and on both sides. A full cylinder, a projection along its axis and a lift outside the chart fail to establish this proof. On the two curved test walls the two methods agree over the complete fitted net. The first graph comparison used 37094 and 37098 accepted rectangles. Checking the two boundary signs on the actual lines of constant v reduces this to 37034 rectangles per wall. The height and slope enclosures still cover every complete rectangle. A plane whose level is attained at a boundary now needs just two rectangles. A cubic crossing the level at 1.25, 1.5 and 1.75 on the same side of the spring still fails the single exit requirement. The initial determinant check takes O(n²) evaluations on an n by n grid and constant storage. Each attempted cell then takes one projection, two local expansions, a derivative enclosure on the smaller chart and a fixed number of interval operations. The work stack grows with subdivision depth.

**Subdivision.** Until a lift can be enclosed, split in the direction with greater bounded displacement of the strip. With a lift, use the larger bound on height change from the partials and the parameter widths. Either split preserves the proof. Only the order and cost of obtaining it can change. One complete turn on the oblique cylinder at radius 1.5 mm and shape 0.5 takes 5142 rectangles on the cylinder and 1966 on the tilted plane. The count on the latter previously exceeded the subdivision budget. The two guided walls of the independent loft test each take 1794 rectangles in both the fixed and the automatic charts. The subdivision limit and the height allowance are unchanged.

**Third derivative jumps.** The height and slope proof needs the first and second partials over each rectangle. Enclose them with the same [Taylor expansion](../kernel/crates/geometry/src/ribbon.rs) used for the predictor and undo the two scale factors to recover the derivatives in chart coordinates. A finite third derivative bound suffices for the remainder. The control with z = max(0, u − 1)³ crosses the jump of the third derivative and checks the height and slope on both sides. A signed enclosure through fourth order would stop there.

**Cost of the moving comparison.** In a diagnostic build of the loft, sampling the CPU during fitting put most of the time in multiplication of the derivative intervals. In a blossom step (1 − t) P + t Q, the order n contribution from the values of the weights uses P⁽ⁿ⁾ and Q⁽ⁿ⁾ directly. For every j below n, multiply Q⁽ʲ⁾ − P⁽ʲ⁾ by the single factor C(n,j) t⁽ⁿ⁻ʲ⁾. [Preparing the factors](../kernel/crates/numerics/src/jet.rs) once per endpoint of the overlap costs O(n²) time and storage. The interpolation uses one product for each positive weight derivative and keeps common motion out of those terms. On the first four loft picks concurrent development builds took 152–154 seconds per Edge before this change and 92–94 seconds afterwards. Processor sharing during workspace tests affected the other four timings. These figures are indicative and are unsuitable for a performance gate.

#### A step with a concave round

The feature in `p10-step-corner` takes three Edges at the inside of a step. The band on the rim has to roll on the earlier curved wall. The first retained knot interval is [−3.53429, −3.38703]. The old rectangle used the entire transverse travel of 9.52450 mm for both support coordinates. It extended to [−13.05879, 6.13747] along the curved wall and included points where projection along the spring normal was singular. A smaller longitudinal interval would still pay for the same transverse travel.

Using the longitudinal travel and both projected transverse velocities certifies the material side on the retained strip. The real file completes the subsequent 1.5 mm Shell as well. In the diagnostic build, the volume is 23274.30938300 mm³ against 23274.30938179 mm³ in the earlier kernel. The areas are 31453.00155789 and 31453.00155820 mm². The centroid coordinates differ by less than 2.4 × 10⁻⁹ mm. This comparison checks the final solid after the offset.

#### Bounding the search around a spring

A small spatial distance to a wall does not imply a small height in an oblique direction. Let P = S(w) + e g be the lift of a strip point into the verified chart. Suppose a second point S(q) in the chart is within τ of P. Write P − S(q) in the frame [A B e], where A and B are the mean partials between w and q. The third coordinate is g. The norm K of the last row of the inverse therefore gives |g| ≤ Kτ. The same [inverse enclosure](../kernel/crates/geometry/src/surface_graph.rs) that proved the graph property supplies K. The separation check outside the chart excludes other witnesses in the searched rectangle.

For each accepted rectangle of the departure check, intersect the height enclosure with [−Kτ, Kτ]. From each end b in v intersect the possible parameters with b + (g − g(b)) / gᵥ using intervals for the height, end height and derivative. A derivative containing zero gives the whole line and loses no point. Take the hull of those parameters and the spring in each row. Bound the displacement to the spring at the same u by the maximum v speed on this hull times the greatest parameter difference. For a witness on the wall add τ. The [returned limits](../kernel/crates/geometric-algorithms/src/departure.rs) enclose every possible contact within τ and smaller tolerances. Remaining inside the limits gives no evidence that a particular point makes contact.

The height used for the material proof and the spatial budget for searching are independent. If the query exceeds the spatial budget, the bound uses the whole transverse travel. The additional work is constant per accepted rectangle, one derivative enclosure per row and one over the whole strip. The fit, exit test and chart orientation are unchanged. The control on a plane checks the physical reach against the exact result for both signs of the slope. The oblique control checks the scaling by the reciprocal normal component of the projection direction.

#### Two springs on a single Face

A closed Sweep can carry both sides of the same Edge on one Face. The two springs of its Fillet then touch the same wall by construction. The signed height and slope proof against each local graph still covers every row over the full width. For the spatial search outside the local graph, [the strip verifier](../kernel/crates/geometric-algorithms/src/blend_build/curvature_fit.rs) assigns each contact to the corresponding half of the section.

| Supports | Width searched from the left spring | Width searched from the right spring |
| --- | --- | --- |
| Different Faces, solver Surfaces or coordinate maps | Entire section | Entire section |
| Same Face, solver Surface and coordinate map | Through v = 0, inclusive | From v = 0, inclusive |

The shared searches use the same wall rectangle, station interval and distance, taking the larger contact tolerance. Their union covers the strip, including its center. Both must succeed. Each row still needs two spatial searches with no extra net or subdivision table. The [quarter-turn square Sweep](../kernel/parts/bugs/curvature-fillet-on-a-quarter-turn-square-sweep.test.toml) exercises this case with an 11 mm G2 Fillet.

#### Beside a run-out

Towards an end that runs out the section gets as thin as the Faces allow, often down to about a micrometre ([the rule of the ends](fillet-profiles.md#6-the-section-where-the-blend-runs-out)). Two proofs take their scale from the section there. The bounds they have to meet are the same as anywhere.

**The box of a thin section.** The [proof of a moving section](#a-moving-reference-over-the-whole-strip) encloses the section between two stations in a box around a prediction and shows with one Newton step that the box holds the exact section. The size of the box is a displacement: every unknown may move the section by the same small length. For that each unknown needs its lever, the displacement of the section per unit of the unknown. A turn moves the far spring by the radius r. A length of a transition moves its joint by itself. A contact parameter moves the contact by the length of the partial there. The middle curvature κ moves the section by w/κ, w being the distance of the two springs, since a change of κ by one share of itself weighs as much as a change of w by the same share. The levers come from the station itself and not from the size of the ball: with r² as the lever of κ, which is right for a section of about a right angle, the box of κ became a thousand times too narrow beside the others at w = 0.004 mm.

The displacement is the linear resolution, and at most a hundredth of the shorter transition: 10⁻⁵ mm is no small change of a section that is a thousandth of a millimetre wide. Between two stations the proof uses the larger of their two boxes. Two neighbouring rows still name the same section at their common station, because both roots have to lie in the inner half of the box of that station, which follows from the station alone.

The [test of thin ends](../kernel/crates/geometric-algorithms/src/blend_build/curvature_tests/thin.rs) lets a ball of 2 mm run between two tubes of radius 24 mm in a T up to just before the point where they touch. The fit is proven up to a last section 0.000038 mm wide with 26 rows. With the old levers a last section of 0.0039 mm took 42 s, and one of 0.0012 mm was not proven.

**The exit beside a run-out.** The departure proof asks every path from a spring to leave the zone of τ = `FIT_ACCURACY` about the wall once and to end beyond it. The far contact lies w²/(2r) over the wall. A section with w < √(2rτ), or 0.0024 mm for r = 2.8 mm, therefore stays in the zone with its whole length. The short continuation beyond the spring leaves the wall only with the third power of its length and stays in the zone already for w below about 0.02 mm.

| Row of the strip | What the proof asks |
|---|---|
| No end of the definition runs out | every path stays above −τ, crosses τ once and ends beyond it |
| Between an end that runs out and the first row that leaves the zone everywhere | every path stays above −τ and crosses τ at most once; it may end inside the zone |
| Every other row of such a strip | as without a run-out |
| No row leaves the zone | the strip is not verified |

Where a path ends inside the zone, the search limits of the row are its whole section. They only bound the places where a contact is looked for, so the wider limit costs time and claims nothing.

**The report 2026-12-26-210150** is a rim of radius 24 mm between an upright cylinder and a fill that is tangent to it at the start of the rim, rounded with the radius 2 mm at shape 0.5. The contact on the cylinder crosses the Edge 0.27 mm after that point. The band begins there with a section 0.00077 mm wide, and the first 0.27 mm of the Edge stay as they are, as with the circle and the conic. The delivered Surfaces were measured with formulas of their own on the exported numbers, at 48 places along each contact Curve down to the last section: the foot on the wall, the two normals and the two curvature forms.

| Contact Curve | Largest gap in mm | Largest angle times ℓ in mm | Largest curvature error times ℓ²/2 in mm |
|---|---:|---:|---:|
| on the cylinder | 9.3 · 10⁻¹⁰ | 4.3 · 10⁻⁹ | 8.6 · 10⁻⁹ |
| on the fill | 9.9 · 10⁻⁸ | 5.6 · 10⁻⁷ | 2.5 · 10⁻⁶ |

The allowance is 3.3 · 10⁻⁶ mm for each of the three, with ℓ the shorter length of the row as in [the contacts between stations](#contacts-between-stations). At the last section the curvature of the band differs from that of the fill by 1.1 · 10⁻⁵ per mm of 0.042 per mm.

#### The closing row

Where both contacts run into a point in which the Faces are tangent, the sections cannot be followed to the end: they get thinner than any proof can resolve, and at the point itself the two walls ask for two curvatures. The [last row](../kernel/crates/geometric-algorithms/src/blend_build/closing.rs) of the band therefore follows no section. It leads from the last proven section straight into the point, where the net has a pole.

**Where it begins.** At a section of the width w on a ball of the radius R the normals of the two walls differ by w/R. Whatever lies between the walls meets either of them within that angle, and over the width it moves a point by w²/R at most. The contact proof allows 3.3·10⁻⁶ mm for the angle on every row. So the closing row begins where w²/R has fallen to that: the contact there is as good as anywhere else on the band, and no new bound is needed.

| R in mm | Width w at the start in mm | Angle between the walls there |
|---:|---:|---:|
| 0.5 | 0.0013 | 0.0026 |
| 2 | 0.0026 | 0.0013 |
| 20 | 0.0082 | 0.0004 |

The row is as long as the walls take to open by that angle. Walls that open by 0.04 per mm need 0.03 mm, walls that open with the square of the way take much longer: 0.7 mm at the rim of the report 2026-12-26-210150 beside a fill.

**How it runs.** Each column of control points goes on with its value, its first and its second derivative and arrives in the point with a given rate. The quartic of these five values repeats a width that falls linearly or with the square of the way exactly, and a height over the chord that falls with the square of either. The join to the band is C². Where the walls open linearly the two contact Curves arrive with rates of their own; where they open more slowly the rates are one, and the two outer rows of control points are a point each.

**What is proven on it.** Both contact Curves lie on their walls within 3.3·10⁻⁶ mm over the whole row. Every other place of the row between them lies within the same distance of both walls, by bounds of its height over each wall. The true sections lie between the walls too, so the row passes them by no more. No curvature is claimed there.

The proof halves the row into cells, each with bounds of the higher derivatives over itself. Bounds of the whole row would not do: beside the pole the derivatives across fall with the distance from it, and a cell there would never get an enclosure. For a conic the weights of the net change only across the band. Every row of its control points is then a rational Curve in v with the same denominator, bounded about its own middle (`Patch::bounds_by_rows` in [`bernstein.rs`](../kernel/crates/geometry/src/bernstein.rs)). So the bounds across follow the width of the band and not its length. A wall takes at most about a hundred cells for any rho from 0.1 to 0.9, also with a small ball and on a long shallow run-out.

**What is refused.** All with `Unsupported.RunOut`:

- Walls that open with the third power of the way or slower. The width of the sections then falls with that power, so all columns of the net arrive in the point with the same first and the same second derivative. The tangent plane at a pole follows from these two alone, and there is none.
- An Edge along which no section is wider than the one the row begins at.
- Walls beside which the last sections cannot be [enclosed](#moving-sections-on-the-guided-lofts), over a piece however short. This happens where a wall bends away from a ball many times as large: a wall of the radius 1.5 mm and a ball of 17 mm. No row up to there could be proven, but the fit would only find out after it has proven all rows before, in minutes. So the question comes before the fit. It decides nothing about sections farther from the end: where only those have no enclosure, the fit still runs up to them.

**What does not work yet on a Body with such a Face.** The Body is checked, measured, exported, unknit and knit, and a hole through the point builds. Three things are refused that mostly build beside the band of a circle. Their causes have not been examined:

- Offset, Thicken and hollowing, with `SurfaceEnds`.
- A cut by a plane across the band near the point, with `IntersectionFailed.NotConverged`, where the walls open with the square of the way. Where they open linearly the cut builds.
- For one size also a second round on an Edge that ends at the band, with `Check.EdgeTooShort`, where the walls open with the square of the way.

#### The eight loft picks on the stored geometry

On each of the two F37 files, select one of the four original Edges at a time in a diagnostic build. Use the actual spring radius 9.913750485973079 mm for the requested 7 mm radius at shape 0.5. Fit between 0 and 80 without inserting either of the two divisions at the section nodes. Each of the eight fits has 18 rows. Each passes the two contact checks and the inverse check. The moving proof takes 806 accepted intervals per pick with an upper bound below 9.954 × 10⁻⁷ mm and normalized reach above 0.33333319 on either side. The [earlier measurements](#moving-sections-on-the-guided-lofts) used 20 rows with explicit divisions and manually combined one-sided enclosures.

For the material check use the two original guided lofts over [−0.5, 1.5] × [−40, 120]. The rectangle extends the domain of the two sections by half its width at both ends of each axis. Measure along the signed coordinate direction of the corresponding side of the square. The first proof used 45546 and 45558 rectangles for the two respective walls on every pick. Replacing the signed fourth derivatives of the graph by the local Taylor bounds also covers walls that are only C2. On all eight picks in 195652 and 201054 this used 45478 rectangles on each of the 16 walls and reproduced the same end cuts. All knots and controls agreed exactly with the preceding fit. This includes the continuations. The [graph calculation](#departure-on-a-support-graph) uses the stored guides throughout. It requires no symmetry of the two walls. This resolves the uncertainty in applying the [quartic argument](#material-on-the-reconstructed-loft) to the slightly asymmetric input. These are individual checks before trimming. They give no assurance about the union of the four cuts or the following features.

The automatic row charts use the solver wall and its actual spring PCurve. Replaying all eight fits with those charts required 2436 accepted rectangles per wall. All 16 checks included the search outside the charts over the stated rectangle. At τ = 10⁻⁶ mm the search on the strip reached at most 0.151 mm from either spring. Keeping only the verified region of the stored net marked all four limits as `EndOfData`, with u from 0 to 80 and v extending approximately 0.33333319 past each spring. All knots and controls were unchanged. The 32 trimmed springs and 64 end images below were checked again on these limited Surfaces. In a development build with four picks in parallel the fit alone took 75 to 83 seconds per Edge. This is still a substantial cost before tracing.

#### Trimming the four loft Edges

Take the fitted strips in the two F37 files through the planes x = 0 and x = 80 mm. On the net between its springs, ∂x/∂u is negative with magnitude above 0.896. The two terminal sections reach at least 0.30184 mm past the respective planes. Each plane therefore cuts the strip exactly once for each v. In both participant orders the intersection search returns one transverse branch with two ends, no other region and no undecided cell. All 64 checks of a returned Curve against a PCurve image pass over the whole branch at 10⁻⁵ mm. The [automated control](../kernel/crates/geometric-algorithms/src/blend_build/curvature_tests/transverse/longitudinal/adaptive/loft.rs) checks the increasing direction of x on a second loft.

**After trimming.** Use the actual spring endpoints on the returned PCurves of the two end cuts. In 195652 and 201054 the retained intervals start near u = 2.02103009 and end near u = 77.97896991. The exact parameter line at each spring supplies a 3D Curve. Verify it separately against its line on the strip and its interpolated PCurve on the support. Then repeat the contact proof for each retained piece of a station interval with the budget of the entire original interval. Across the eight picks and both participant orders, all 32 retained contacts passed, including 64 whole-interval comparisons of a spring Curve and a PCurve. Reusing the geometry layer for sections and end rows preserved every stored knot and control bit for bit.

The four stored nets match between files, including all knots and controls. All controls of a strip stay in one quadrant in the yz plane with both coordinate magnitudes above 43.09 mm. By the convex hull property the four cuts stay apart. Use each fitted net and the [symmetric reconstruction](#material-on-the-reconstructed-loft) of the original walls for an independent estimate of the resulting solid. At fixed x the section closes to the old corner (y₀,z₀) by two straight lines. Integrate ((y − y₀) dz − (z − z₀) dy)/2 on the new arc. The two lines contribute zero. For a second computation on the original parameter grid replace dy and dz by xᵤ yᵥ − xᵥ yᵤ and xᵤ zᵥ − xᵥ zᵤ respectively and integrate in u and v between the plane cuts. Take the magnitude after integration for each strip. For the area, integrate the retained ruled walls up to the two contact lines, the trimmed strip and the two planar ends.

| Quantity | Before F37 | After the four cuts |
|---|---:|---:|
| Volume in mm³ | 1084386.97255 | 1078868.22187 |
| Area in mm² | 72692.56346 | 71220.77767 |

The two volume calculations agree within 0.00001 mm³ at orders 16, 24 and 32 of Gauss integration. The area varies by less than 0.00001 mm² over those orders. The measured starting Body differs from the reconstruction by about 0.000011 mm³. These are independent comparison values for the sewn result. The differences measure numerical agreement and omit the uncertainty of the reconstruction, contact fit and subsequent operations.

#### Sewing the four loft Edges

The [operation](../kernel/crates/geometric-algorithms/src/blend_build/blended.rs) now uses the spring solve for the size law, then fits the normalized G2 sections when the two supports are regular and no symmetry supplies the band. The [fitted Surface](../kernel/crates/geometry/src/blend.rs) and both PCurves share the station grid. The [contact check](../kernel/crates/operations/src/blend/trace.rs) repeats the position and differential checks on the two retained intervals after the wall cuts. The [material test](../kernel/crates/geometric-algorithms/src/blend_build/curvature_fit.rs) checks the departure on the original supports.

The first replay of both original four-Edge selections, 195652 and 201054, reached the following feature. The solid after F37 has volume 1078868.22188 mm³ and area 71220.77767 mm² in both files. The centroid agrees with (40, 0, 0) mm to within 0.000001 mm. The independent [integration](#trimming-the-four-loft-edges) used the four separate strips and the original walls. In this replay F39 Chamfer 1 stops on Edge 130 when its section solve fails to converge near −9.89072905. The two Fillet successes alone add no complete translations.

The [continuations for end cuts](#growing-the-band-for-an-end-cut) reproduce those measures in both original files. The check of each join covers the previously fitted rows too. Each file fits four original strips of 18 rows and 806 proof intervals apiece. The continuation of each strip adds two chunks at either end. The diagnostic runs took 446 and 474 seconds respectively, including the subsequent Chamfer attempt. These single-threaded measurements used a development build with native CPU instructions and concurrent jobs. They establish the cost on this machine only.

#### The Class A shell after the rounds

The two files `classa-fillet-g2` and `shell-crosses-itself-demo-part` have identical located inputs. Both pass the original F4 Back rim G2, the island and its three Fillets. The last solid before Shell has volume 88863.28248174 mm³ and area 24010.43625625 mm² in both runs. Replaying the same nine features in the earlier kernel gives volume 88863.28248101 mm³ and area 24010.43625655 mm². F11 Hollow 1 stops at the limit of the Surface on Face 152, created by Fillet 5. This establishes that the later features can use the fitted band. It leaves the construction of the requested offset open.

In the same diagnostic configuration the Class A file took 1007 seconds with a fresh moving comparison on every enlargement and interval checks during every trial. With the [transfer proof](#bounding-a-change-of-basis-at-an-end-cut) and [station checks before interval checks](#adaptive-rows) it took 236 seconds. The second file took 243 seconds. On the [spline arch](#two-repository-parts), the number of section solves fell from 2845 to 1022, with a volume change below 2 × 10⁻¹¹ mm³.

#### Structural joins and the intersection search

The [join list](../kernel/crates/geometry/src/nurbs.rs) describes the partition of the construction. A derivative enclosure can prove higher continuity than the construction promises at a join. Use that proof for the local expansion without changing the pieces reported to the intersection search. In particular, the [per-span bounds of the loft weights](../kernel/crates/geometry/src/loft_surface.rs) supply a fourth derivative in v within a single span. The [signed enclosure over the union](../kernel/crates/geometry/src/guided_loft_surface.rs) can also prove this bound across a join. A search using the inexpensive bounds and a local proof using the tighter bounds share the same span data. There is no extra query of singular lines per [Taylor patch](../kernel/crates/geometry/src/approximation.rs).

Hiding the end joins of affine weights changed the march in `224626` from 548 to 624 steps. Restoring those joins restored the original march. In `151903`, even with the joins restored, allowing the intersection search to take a cubic across a structural C2 boundary changed the result of the Boolean in Mirror 1. Restricting only that patch restored the intersection but left Hollow 1 in `181832` and `204515` at 18658 isolation parts against the snapshot of 7158. Restricting the per-span bound at its source covers both searches. The [local expansion](../kernel/crates/geometry/src/blend_curvature/moving/charts/smooth.rs) and [Curve enclosure](../kernel/crates/geometry/src/curve.rs) intersect the two sources of bounds before checking finiteness. Discarding an interval on the inexpensive bound alone rejected a smooth crossing on each of the two test lofts. The three experiments concern changes of subdivision. None establishes that the tighter bounds are inaccurate.

### Fitting against the moving reference

**Use each chart's own slope.** At a shared knot the third derivatives of the supports may have two limits. A solve at the knot can return the derivative from the other interval. On the second general Edge of the mouse this happened at u = −28.3003657483. The bound was 3.053 × 10⁻⁶ mm after ten halvings and 1.527 × 10⁻⁶ mm after eleven. The motion of the *predictor* was wrong. The [moving check](../kernel/crates/geometry/src/blend_curvature/moving.rs) now evaluates the residual and its partial derivative with respect to the guide parameter together, using the chart of the interval and the actual derivative of the size law. With the same Jacobian J solve for the Newton correction and the slope from J x′ = −Fᵤ. Only the predictor uses these approximations. The residual and contraction checks still cover the whole interval. This removes the dependence of the predictor slope on which span supplied the sampled derivative. The first run using the chart slopes needed 109 accepted intervals for this Edge. With the sampled slopes and a larger diagnostic subdivision budget the same fit needed 127.

**Make the comparison part of refinement and coarsening.** On the fourth general Edge of the mouse, one row runs from −27.8351569596 to −27.4582888579. Sampling the midpoint at 513 normalized section places gave a largest distance of 8.585 × 10⁻⁷ mm. The row also passed the full section check at the midpoint. At (u, v) = (−27.7056085497, −0.1681349523), direct evaluation of the fitted Surface and the prescribed section gave **1.005663 × 10⁻⁶ mm**. This is inside the band. Even unlimited subdivisions of the proof could not make this fit meet its 10⁻⁶ mm allowance.

The [adaptive fitter](../kernel/crates/geometric-algorithms/src/blend_build/curvature_fit.rs) now has one whole-row comparison for trial fits, trial merges and the independent final check. Use the actual pair of fitted end stations, solve the intermediate ball positions on their branch, and bisect the proof where the bound is too large or unavailable. Where the proof stops, return the unresolved subinterval and bound to the [existing fit loop](../kernel/crates/geometric-algorithms/src/blend_build/longitudinal.rs). That loop subdivides the row or rejects the proposed merge. This is the same proof at both stages. The method retains one station per fitted knot including both sides of a joint and the depth-first proof stack. Each trial interval needs evidence for the actual controls it returns. Ordinary profiles are unaffected.

**Checking successive trials.** An added station can change the whole interpolant. Use the [change of basis bound](#bounding-a-change-of-basis-at-an-end-cut) on each previously verified row with exactly the same u interval, reference and branch. Bound the displacement of the rolling centre too, from all the Bernstein coefficients of the difference. Add the larger displacement to the error, subtract the transverse velocity change from the lower bound on forward motion and intersect the certified reach with the extent of the new net. When that fails to establish the original budgets, repeat the moving comparison. Recheck both spring images and the inverse conditions on the new geometry.

The [trial comparison](../kernel/crates/geometric-algorithms/src/blend_build/curvature.rs) retains two shared nets and two arrays of bounds per smooth interval, independent of the number of trials. At fixed degree, each transfer costs a search for the row and a scan of its transverse patches. [Perturbations](../kernel/crates/geometric-algorithms/src/blend_build/curvature_tests/transverse/longitudinal/adaptive.rs) of the centre alone, translation of the net and reversal of its transverse derivative check the separate terms.

In isolated solves on the original second and sixth mouse Edges this reduced the fit times from 156 to 38 seconds and from 234 to 53 seconds. The results used 81 and 90 rows with 772 and 864 proof intervals respectively in both runs. These are elapsed times on the development machine with other jobs running. Each measurement stops before assembly of the run.

For the row above the comparison first failed on [−27.7497727803, −27.7494047451] with an upper bound of 1.000735 × 10⁻⁶ mm. This establishes that the proof was inconclusive there. The separate witness above establishes a real violation. After refinement, direct evaluation at that same witness gave 1.270 × 10⁻⁷ mm. The new fourth Edge has 64 rows. All of them pass. On two planes the [regression test](../kernel/crates/geometric-algorithms/src/blend_build/curvature_tests/transverse/longitudinal/adaptive.rs) applies the deliberate displacement to the single-span candidate. A split removes it. Reintroducing that candidate cannot merge away the new knot.

#### Sharing the blossom arguments on both sides

A second CPU profile on the loft attributed most samples to restricting the moving polynomials to the overlap with each fitted rectangle. The coefficient at index k of a degree n polynomial is its blossom with n − k copies of the left argument and k of the right argument. Split the coefficient indices before m. All m coefficients on the left have at least n + 1 − m left arguments in common. The others have at least m right arguments in common. Apply each of these common prefixes once by [de Casteljau steps](../kernel/crates/geometry/src/bernstein.rs) and recurse on the two smaller control polygons. They occupy exactly n + 1 entries together.

The balanced split takes O(n²) steps, one scratch row and logarithmic stack depth. A quintic requires 38 vector interpolations, down from 50 when sharing only the left prefix. Polynomial blossoms are symmetric in their arguments. Different orders can give different widths in interval arithmetic while enclosing the same result. Continue to evaluate individual points and their corresponding enclosures in the same argument order. The tests compare the intervals with an independent evaluation of each coefficient and check exact reproduction of an affine polynomial at every supported degree.

Replaying the four distinct inputs once in each instrumented build gave the following user CPU times. Both runs include the [Lane measurements](#sampling-the-sewn-edges). Other jobs ran on the same host. Two interleaved runs of five single-threaded fit tests took 54.86 and 48.85 seconds before the change, 48.38 and 47.10 seconds after it.

| Input | Previous seconds | Balanced seconds | Previous peak KiB | Balanced peak KiB |
|---|---:|---:|---:|---:|
| Step | 34.39 | 26.61 | 110800 | 111552 |
| Class A | 250.69 | 178.78 | 247276 | 266616 |
| Mouse | 310.05 | 222.52 | 277972 | 292712 |
| Loft | 510.48 | 393.13 | 879100 | 877904 |

The feature outcomes, solid measurements and continuity samples agreed. The recorded bounds on the mouse changed in 34 of 78 extension records. The largest change to a position bound was 2.18 × 10⁻¹¹ mm. The largest position bound stayed at 9.999904 × 10⁻⁷ mm in both runs, below the unchanged 10⁻⁶ mm limit. Both reaches, the forward derivative bounds and the numbers of intervals agreed. The other three inputs had identical records.

#### Moving checks across the six files

Use the [general Edges reached on the first pass](#all-general-edges-reached-on-the-first-pass). Continue the measurements without changing the feature refusal. The polynomial experiment identifies guide knots and measured spring crossings of support knots in their original coordinates. Hold every such division fixed while fitting. This changes the mouse from 305 to 371 rows. It includes cuts at changes of polynomial where the geometry may remain smooth. The loft experiment uses the [local expansions](#moving-sections-on-the-guided-lofts) for the final comparison. It keeps its original fits. Each measured Edge also rejects a displacement between the sampled stations.

| Input | General Edges | Fitted rows | Trial intervals checked | Final proof intervals | Position bound in mm | Reach A / B |
|---|---:|---:|---:|---:|---:|---:|
| F37 loft, each file | 4 | 80 | Final comparison only | 3184 | 9.94 × 10⁻⁷ | 0.3333 / 0.3333 |
| F4 second round, each file | 4 | 88 | 384 | 224 | 7.25 × 10⁻⁷ | 0.3749 / 0.3749 |
| F5 mouse | 8 | 371 | 636 | 520 | 9.91 × 10⁻⁷ | 0.2489 / 0.3263 |
| F3 step | 1 | 28 | 46 | 58 | 8.91 × 10⁻⁷ | 0.3333 / 0.3333 |

A trial interval is one whole fitted row submitted for comparison, including resubmissions during refinement and coarsening. A final proof interval is an accepted subdivision of such a row on the retained fit. The full spring checks and inverse checks pass on the measured fits. The movement checks concern the represented charts. Input extraction, incident limits at general chart changes, material on arbitrary supports, trim, sewing and subsequent edits still need verification. No general G2 Surface has been enabled by these measurements.

### Tangency and the length used for comparison

**Problem.** The [comparison across a shared section](#tangency-across-the-shared-section) uses the fitted knot spans on the two sides to determine how far the Surface travels. The [budget](../kernel/crates/numerics/src/accuracy.rs) keeps this length fixed while subdividing a proof. Refitting or inserting a knot can still change the initial length. The position allowance stays the same while the permitted angular difference grows as the spans shorten.

On the [371-row mouse fit](#moving-checks-across-the-six-files), 109 of the 112 shared sections pass the complete tangent check, including the continuations. Many of these sections just separate two polynomials on the same smooth input. Three failures at changes of the third derivative of the extrusion include both failures of the earlier fit. To isolate the effect of the lever, keep each Surface and each transverse interval unchanged. Use the same comparison on the complete section with only the incident longitudinal extent used for the budget reduced. This is equivalent to using the nearer knot for that measurement after a subdivision. The position and the two normal fields on the section do not change.

| Edge | u | Full extent | Half | Quarter | Eighth |
|---|---:|---|---|---|---|
| Sixth | −28.432345228 | Fails | Passes | Passes | Passes |
| Sixth | −13.731789503 | Fails | Passes | Passes | Passes |
| Eighth | −13.927705116 | Fails | Fails | Passes | Passes |

A further comparison uses the prescribed sections alone. On each of the four Edges on an older round, solve the two spring crossings of the extrusion knots. Use each one-sided velocity with the corresponding transverse derivative to get the unit normal. Take 1025 equally spaced v values from −1 to 1. The table gives the largest sampled difference and the result of multiplying it by the local half length T/2 of the prescribed layout. The allowance would be 3.333… × 10⁻⁶ mm. This comparison tests sensitivity to the scale of the measurement. Passing samples cannot certify a complete section.

| Edge | u | v | Difference of unit normals | T/2 in mm | Scaled difference in mm |
|---|---:|---:|---:|---:|---:|
| Second | −28.30037 | −0.17773 | 2.2311 × 10⁻⁵ | 3.247 | 7.244 × 10⁻⁵ |
| Second | −13.97937 | −0.14063 | 4.5539 × 10⁻⁷ | 3.325 | 1.514 × 10⁻⁶ |
| Fourth | −27.83516 | −0.13672 | 1.8174 × 10⁻⁵ | 4.320 | 7.851 × 10⁻⁵ |
| Fourth | −14.43165 | −0.13672 | 1.8617 × 10⁻⁵ | 4.319 | 8.040 × 10⁻⁵ |
| Sixth | −28.43235 | −0.15820 | 2.4358 × 10⁻⁵ | 3.956 | 9.637 × 10⁻⁵ |
| Sixth | −13.73179 | −0.21289 | 2.5540 × 10⁻⁵ | 3.879 | 9.907 × 10⁻⁵ |
| Eighth | −28.24661 | −0.14063 | 2.8785 × 10⁻⁷ | 3.321 | 9.559 × 10⁻⁷ |
| Eighth | −13.92771 | −0.17773 | 2.2257 × 10⁻⁵ | 3.246 | 7.225 × 10⁻⁵ |

For these places, on the nominal untrimmed Edges, the chord from the measured station to the nearer end of the Edge at the same v measures 13.77 to 14.09 mm. The corresponding half lengths are 3.24 to 4.33 mm. Even this lower bound on travel to the end is longer than the half length. Six of the eight sampled differences exceed the allowance at that scale. The effect of trimming or an intervening change in the prescribed motion still has to be checked.

#### Crossings on the retained springs

To check a trimmed spring, intersect its **fitted support PCurve** with the parameter lines where derivatives through third order can change. Use the same [parameter search](../kernel/crates/geometric-algorithms/src/lib.rs) as the [mass calculation](../kernel/crates/analysis/src/mass.rs), including the shift of the parameter chart. Work one polynomial span at a time and combine the point and interval results separately on each line. Keep each interior endpoint of the resulting intervals once. The [spring verification](../kernel/crates/geometric-algorithms/src/blend_build/curvature_fit.rs) partitions the estimate at those places. Each subinterval retains the original row's length for the contact check. Position is still checked on the actual Curve and both PCurves over the full retained interval.

A [quintic control](../kernel/crates/geometric-algorithms/src/curve_curve.rs) with first coordinate t has heights 1, 0, 0, 1 at t = 0, 1, 2, 3. Its first two height derivatives vanish at these places. A search on the whole PCurve returned an isolated touch at 1.5. The spring actually follows the line throughout [1, 2]. The span calculation returns 1 and 2, also after a chart shift. The controls include a single crossing at 0.5, a single touch at 1 and coincidence along the entire PCurve.

Count one check per side each time a retained spring is submitted, including continuations and checks before and after the cuts. Replay one of each distinct input. The counts include repeated checks of the same Edge.

| Input | Checks | Lines in the parameter boxes | Checks with interior cuts | Interior cuts |
|---|---:|---:|---:|---:|
| Class A | 96 | 132 | 48 | 132 |
| Loft | 48 | 224 | 48 | 128 |
| Mouse | 220 | 32 | 16 | 32 |
| Step | 12 | 22 | 6 | 22 |
| Total | 376 | 410 | 118 | 314 |

For example, the step crosses at u ≈ ±1.178097245 on [−3.534291735, 3.534291735]. One loft check has four candidate lines and two crossings, at u ≈ 2.021030110 and 77.978969890. Compared with intersecting the full PCurve on these inputs, the number of cuts in each check agrees and the largest change of parameter is 4.27 × 10⁻¹⁴ or less. All sampled sewn Edge results below agree with the run before the partition.

A cut of the fitted contact is evidence about the delivered Surface. The [motion of the prescribed section](#tangency-of-the-prescribed-sections) still needs its own one-sided ball solutions to locate and classify a change in the reference. In particular these cuts alone cannot classify a crease on the mouse.

#### Sampling the sewn Edges

Replay one representative of each distinct input through the Fillet. Immediately after sewing, sample both Lane images on every smooth Edge incident on a new Face at 129 equally spaced parameters, including both ends. Use [the independent analysis](../kernel/crates/analysis/src/continuity.rs) to measure their separation, the angle θ between the oriented normals and the difference Δκ of normal curvatures across the Edge. The following maxima are in mm. For the fitted springs at v = ±1 use the local length L of their complete station interval, the lesser of the interval width times the bound on |Su| and the bound on |Sv|. Include both lengths at a shared station. The allowance for each column is 3.333… × 10⁻⁶ mm.

| Fillet | Fitted springs | Gap | L θ | L² abs(Δκ) / 2 |
|---|---:|---:|---:|---:|
| Step | 2 | 5.89 × 10⁻⁹ | 1.52 × 10⁻⁸ | 4.48 × 10⁻¹⁵ |
| Class A F4 | 8 | 1.97 × 10⁻⁸ | 5.08 × 10⁻⁸ | 6.79 × 10⁻¹⁴ |
| Class A F9 | 8 | 9.82 × 10⁻⁹ | 2.53 × 10⁻⁸ | 1.24 × 10⁻¹³ |
| Class A F10 | 8 | 1.46 × 10⁻⁷ | 3.93 × 10⁻⁷ | 2.12 × 10⁻¹³ |
| Mouse | 32 | 3.79 × 10⁻⁷ | 9.94 × 10⁻⁷ | 2.23 × 10⁻⁷ |
| Loft | 8 | 5.69 × 10⁻⁸ | 1.77 × 10⁻⁷ | 8.99 × 10⁻⁹ |

All 66 pass in these samples. The interval check during construction covers the entire spring and compares the full second fundamental forms including the mixed term. Sampling gives an independent check of the actual Lane correspondence after topology changes. It cannot certify the interval.

The standard analysis question `missed_continuity` uses the diagonal of the union of both Face boxes and the full Edge tolerance at each order. Count the first missed order on each smooth Edge. Include the springs of the exact symmetric pieces here. A spring can join two new Faces, as Edge 61 does on the step. The other column group covers the shared sections between bands. Its G2 column is diagnostic wherever the requested seam order is only G1.

| Fillet | Springs | Miss G1 | First miss G2 | Shared sections | Miss G1 | First miss G2 |
|---|---:|---:|---:|---:|---:|---:|
| Step | 8 | 0 | 0 | 2 | 2 | 0 |
| Class A F4 | 16 | 0 | 0 | 8 | 0 | 8 |
| Class A F9 | 16 | 0 | 0 | 8 | 8 | 0 |
| Class A F10 | 16 | 4 | 0 | 8 | 8 | 0 |
| Mouse | 32 | 8 | 2 | 16 | 12 | 3 |
| Loft | 8 | 0 | 8 | 0 | 0 | 0 |

For example, the loft gives a curvature difference of 1.0494 × 10⁻⁹ per mm. At 305.13 mm that contributes 4.89 × 10⁻⁵ mm, above an Edge tolerance of 10⁻⁵ mm. The largest local length on those springs is 5.80 mm rounded up. On the step the two shared sections miss tangency by the whole-Face test at angles of 2.267 × 10⁻⁶ radians. The largest angle at a shared section of the mouse is 7.178 × 10⁻⁵ radians. The Face diagonal depends on distant trims and the station length depends on the fit. Neither settles which joins of the prescribed sections permit a smooth continuation. Keep the two scales separate until the physical interval and required continuity have been established.

#### A fixed physical scale for a G2 join

**Proposed for sign-off.** This changes the initial length used to test tangent agreement across a shared section. It preserves the [tangent and curvature allowances](#signed-off-decisions) and the existing criteria for where a crease is permitted. The separate comparison of each spring to its support remains to be examined for the same dependence on fit spans.

**Rule.** Determine the lever from the prescribed incident strips before approximating them. Keep it through every projection, fit, split, merge and test of the same physical join. At each normalized transverse place take the shorter of the half length T/2 of the common section layout and the larger of the two longitudinal travels there on the incident strips. Measure travel on the prescribed Surface at fixed normalized v to the end of the smooth physical interval on each side. That interval ends at a retained boundary or a change in the prescribed section or its first derivative. A seam or a knot that preserves these data leaves the interval unchanged. Count one circuit for a closed interval. A change to the actual retained boundary requires measuring the length again.

Bound the lever together with the normal difference. A chord between two known regular stations bounds travel from below. An integral of speed bounds it from above. Either direction can use the layout half length as an upper bound on the final lever. Refinement of a numerical bound must keep the integration domain fixed. Check both the prescribed and delivered section at that same scale.

| Evidence over the retained join | Consequence for the tangency check |
|---|---|
| Common position, regular incident strips and a resolved physical scale, with the upper bound on the scaled normal difference within the allowance throughout | Tangency verified for this join. |
| A lower bound above the allowance at a retained place in the prescription | A smooth join is incompatible with the prescription there. A crease still requires permission. |
| Prescribed tangency established and a lower bound above the allowance on the delivered fit | The approximation fails. Refit before repeating the same test. |
| The section positions disagree, a limit or scale is unresolved, or neither inequality is established | Follow the [boundary contract](#construction-and-boundary-cases) for a missing shared section or insufficient evidence. No inference of a crease from exhaustion. |

The comparison needs the limits of both physical intervals, the common layout and bounds for the reference travel. For n interval pieces, prepare the intervals in one walk in O(n) time and storage. At a fixed transverse place, checking the chord and half length costs two station evaluations per side at most. Where the result needs a tighter bound, integrate the reference speed with the differentiated offset and layout equations, with work proportional to the number of integration intervals and a stack proportional to the subdivision depth. Retain the same evidence for the fitted comparison. Test the three scale changes above, the tilted and untilted polynomial sweeps, a periodic seam, reversed order, an actual shortened trim, and both positive and negative fit controls. Adding a knot to a fixed Surface must leave the classification unchanged.

### A curvature-continuous corner and the following Shell

The three copies of `p17-shell-at-the-radius` have the same 60 × 40 × 25 mm box. F3 rounds the four vertical Edges and the upper perimeter with a 2 mm curvature section of shape 0.5. F4 opens the bottom and offsets inward by 1.99 mm. Each upper Vertex joins three congruent extrusions. The earlier result matches tangent planes at all twelve seams and fails the curvature check at every one. **Matching curvature there is possible. It still leaves the interior curvature undetermined.** Two independent constructions below give opposite results for the regularity of the inward offset.

#### A common section at all three seams

Use outward coordinates relative to the centre of the spring ball. The planes lie at coordinate a = 2.832500138849451 mm. In the first quadrant let the symmetric section C = (x, y) run from (0, a) to (a, 0), with unit tangent (cos α, −sin α), outward normal n = (sin α, cos α) and curvature κ = dα/ds for arc length s. Define f(0) = 0 and f′(x) = sin α. Reflection gives f′(y) = cos α. Differentiating with respect to s gives f″(x) = f″(y) = κ, including the limits at the ends. Curvature vanishes at both plane contacts. Extend f by zero for negative arguments and linearly beyond a. This gives a convex C² function.

On C the derivative of f(x) + f(y) vanishes. Consequently the level set

```text
f(x) + f(y) + f(z) = f(a)
```

contains the prescribed section at z = 0 and follows the extrusion for z < 0. The gradient on the seam is (nₓ, nᵧ, 0), of length one. The Hessian there is diagonal with entries κ, κ, 0. Its restriction to the section tangent and the extrusion direction has entries κ and zero, with zero mixed term. This gives the entire second fundamental form of the band. Permuting coordinates proves the other two seams. At their shared ends the same formula gives the plane data. A positive argument on the level set has positive derivative, so the gradient never vanishes.

At the diagonal 3 f(q) = f(a) both principal radii equal √3 f′(q) / f″(q). For these sections each is **between 1.9490 and 1.9493 mm**. The scale of the 1.99 mm inward offset in a principal direction of radius R is 1 − 1.99/R. It is positive at the seams and negative in both directions at the diagonal. Continuity forces a singularity between them. This rules out a regular untrimmed parallel there. It says nothing about whether a suitable trim could remove that singularity.

#### A regular parallel with the same boundary

Choose b strictly below the minimum radius of C. Apply the same construction to Cᵦ = C − b n. Its derivative is (1 − bκ) times the original derivative. It has the same normal, curvature κ/(1 − bκ) and end coordinate a − b. Integration gives

```text
fᵦ(x − b nₓ) = f(x) − b nₓ²/2
fᵦ(a − b) = f(a) − b/2.
```

Take the outward parallel at distance b of the resulting convex region. On each seam this restores C exactly. The outward parallel changes each principal curvature K to K/(1 + bK), restoring the band curvature and the zero longitudinal curvature. The nearest point on a closed convex region is unique. The positive tangential scales 1 + bK give a regular parallel with continuous normal derivatives. It stays inside the three original planes since the inner region reaches at most a − b in each coordinate.

Every outer principal radius is at least b. An inward offset d < b therefore lies on the outward parallel of distance b − d of the same region, with tangential scales at least 1 − d/b relative to the outer Surface. Taking b = 1.99903534202511 mm leaves a scale above 0.00451 everywhere at d = 1.99 mm. Both diagonal radii now lie **between 2.2788 and 2.2792 mm**. The two interiors differ even with identical boundary positions, normals and curvature tensors. The choice of b here is a witness derived from the section, independent of the following feature.

#### Reproducing the bounds

Use the [layout](../kernel/crates/geometry/src/blend_curvature.rs) with zero spring curvatures, contacts a Y and a X and three quintics. Enforce exact symmetry in a comparison Curve to avoid assuming that rounded controls have zero bending at a plane. Give each piece its own unit interval for the comparison. For the first piece retain the last three controls P₃, P₄, P₅ and the first interior abscissa λ. Use (0, a), (λ, a), (2λ, a) at the start. The middle begins at P₅, 2P₅ − P₄, P₃ + 4(P₅ − P₄) for equal first and second derivatives. Reflect and reverse these three to complete the middle, and the first piece to obtain the last. With outward rounding the largest norms of the control differences from the stored pieces are below 1.61 · 10⁻¹⁴ mm in position, 1.44 · 10⁻¹³ and 1.01 · 10⁻¹² mm for the first two derivatives in local coordinates.

On the symmetric Curve the controls give x′ ≥ 0 and y′ ≤ 0. The [Bernstein products](../kernel/crates/numerics/src/bernstein.rs) for S = x′² + y′² give 2.46661 < S < 2.46821 on all three pieces. Those for B = y′x″ − x′y″ are positive except for the two plane ends where B = 0. The lower bound from min(S)³ᐟ² / max(B) on each piece exceeds 1.99904534 mm. The witness subtracts one linear resolution from the slightly smaller bound 1.9990453420251089 mm obtained directly on the stored pieces.

For a separate interval check of the diagonals, divide each unit interval into 16384 equal parts. Integrate −x′y′ by its polynomial primitive on each part and divide by the range of √S there. Sum to enclose f(x), including f(a) between 1.10056050 and 1.10056055 mm. Bound S, B and y′ by their midpoint values plus the hull of their derivative controls times the distance from the midpoint. Keep every part that can contain 3 fᵦ(x − b nₓ) = fᵦ(a − b). One part remains at zero shift and six at positive shift. Evaluating b + √3 nₓ (S³ᐟ² / B − b) over the retained parts gives the radius intervals above.

The volume comparison has little power to distinguish corners. Put U = 60 − 2a, V = 40 − 2a, W = 25 − a and let L be the section length. The planar strips and eight extruded portions of the regular shell contribute

```text
d (UV + 2UW + 2VW) + (2U + 2V + 4W) (Ld − πd²/4).
```

The section strip area follows by integrating 1 − tκ over t from 0 to d and using a total turn of π/2. Bounding L by the three speed intervals and allowing anything from zero to a³ for each remaining corner gives 13202 to 13295 mm³. That entire interval is within the [one percent tolerance](../tools/fwpart_compat.py#L85) of the earlier 13259.6280 mm³. The comparison cannot replace seam and offset checks.

This establishes feasibility for identical symmetric sections on orthogonal planes. It supplies neither a rule for choosing the interior on arbitrary boundaries nor a stored patch with verified inversion, trimming and sewing. The [corner restriction](#construction-and-boundary-cases) remains in force.
