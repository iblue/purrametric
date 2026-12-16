# General curvature-continuous fillet

## Goal and principle

Build the G2 band on regular supports without symmetry, including a radius course and a ball solved from chord width. The spring ball determines the contacts. The layout and the Hermite pieces of [the curvature section](fillet-profiles.md#2-curvature-continuous) determine the Curve at every station. The band must reproduce that Curve within a declared error, meet both supports to second order and retain the intended material. Folding is an exact evaluation of the same construction under a symmetry.

**Signed off by the user on 2026-12-15. Implementation pending.** This document governs the G2 net in [Stage 4](fillet-profiles.md#stage-4-the-procedural-surface-of-every-section). It supersedes the earlier requirement to rebuild the section on wedge intervals with a common speed and to reproduce every section exactly in v. The existing folded construction stays unchanged. The [counterexample](#a-second-intersection-on-a-regular-input) shows why.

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

## Cost and exit criteria

This is a geometry and intersection change across pm-geometry, pm-geometric-algorithms and pm-operations. The main cost uncertainty is the refinement needed to represent moving joints and certify the contact intervals. The first implementation milestone ends with a measured comparison of the representation on exact stations, before changing the operation.

For m controls across and n quintic spans along, the fitted data take O(mn) space. A section coefficient with two UV pairs occupies 8(3m + 4) bytes before metadata, 320 bytes at m = 12 against 104 for the present profile. The 12 and 9 controls of Stage 4 are starting sizes for three and two pieces. Refinement can increase them. Each station adds a three-variable layout and one linear solve for its rate. Fixed-degree banded least squares is linear in controls plus samples with fixed constraints. Patch count before further subdivision is n times the number of transverse spans. Measure peak controls, allocation, spans, subdivisions, time and memory. Keep ordinary profiles at their existing storage cost and keep evaluation allocation-free.

Compare shape 0.1, interior shapes, the limit approaching 1 and shape 1. Include periodic seams, changed support frames, radius and width courses, extensions in different orders, poor transversality and a failed layout. Check both spring Curves, forward motion, support side, topology, area, volume, centroid and subsequent edits. Repeat with reversed selections, trace on and off, and nearby sizes. Run the kernel gate and the [file-by-file compatibility comparison](fwpart-compatibility.md) against the current baseline before landing.

## Evidence

### A second intersection on a regular input

Independent numerical reconstruction of the curved-support test in [the section tests](../kernel/crates/geometry/src/blend_curvature.rs#L756). The ball centre is (0, 0), its radius is 1 mm and the contacts are (1, 0) and (0, 1). The first trace is a circle of radius 3 mm centred at (−2, 0), the second is the line y = 1. The turn is π/2, shape is 0.3 and G3 is off.

Solving the layout gives (L₀, Lₘ, L₁) ≈ (0.40846388, 0.93530677, 0.27741164) mm and κ ≈ 1.17561153/mm. The wedge shares with common speed instead give Hermite speed factors (0.37411899, 0.87294431, 0.37411899) mm on the three unit intervals. For the last transition let t run from 0 at the plane spring to 1 at its joint. The signed distance y − 1 in mm, rounded for display, is

```text
current      t³ (−0.0149932248 − 0.0002279467 t + 0.0001711536 t²)
superseded   t³ (+0.0112605767 − 0.0370358388 t + 0.0107252442 t²)
```

The current factor stays negative. The superseded one changes sign, with a second root near t = 0.336918. Its excursion on the opposite side reaches 0.00004175 mm, over four times the kernel linear resolution. Both polynomials match position, tangent and curvature at t = 0. This is a geometric change before any fit along u. Integration with 16 and 32 Gauss–Legendre nodes agreed at the precision shown. This calculation tests the superseded formula independently of any procedural implementation.

### Compatibility scope

The compatibility diagnosis and triage at `0144c1e50` record six curvature stops at unsupported Surfaces across four distinct feature prefixes. All six cached inputs request G2. Keep every file as an acceptance case.

| Feature | Files | What to check |
|---|---|---|
| F37 | `195652-cannot-extend-surface`, `201054-extend-surface-c0-knots` | Four Edges of a loft, then downstream references |
| F4 | `classa-fillet-g2`, `shell-crosses-itself-demo-part` | A run after an earlier G2 round, then later fillets |
| F5 | `p06-mouse-freeform` | Free-form history and a preceding round |
| F3 | `p10-step-corner` | Three selected Edges. Check the corner separately. |

Three other files stop at unsupported Vertices and one at intersection. The six Surface stops measure exposure to the missing capability. They do not predict six complete translations.
