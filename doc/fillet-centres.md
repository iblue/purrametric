# The coordinate of a rolling ball

## Goal and principle

Build the same connected band regardless of its division into Edges, the position of a periodic seam or the direction of traversal. A constant radius fixes the two support offsets. Their connected intersection carries the sections. The selected run supplies the side, the initial branch, limits and any imposed controls. Losing the projection of the centre onto the Edge does not end a contact.

## Mixed corners

Where concave and convex chains end at a common Vertex, one set of bands changes the supports and the remaining lengths available to the other set. The same choice applies to a [Chamfer](chamfer-corner.md). Count chain ends at each mixed Vertex. A Vertex with three ends votes for the convexity that appears once. If all votes agree, that convexity goes first. Without a vote or with conflicting votes, the automatic order starts with the convex bands.

| Chains at the start | First attempt | If it fails |
|---|---|---|
| A common Vertex and an explicit order | Apply the specified order | Keep the failure |
| A common Vertex and automatic order | Use the votes above | Try the opposite order once if a section remains unresolved, a cap is missing or sewing cannot make a closed manifold. Keep other failures, including a consumed chain or a proven size limit |
| Mixed chains without a common Vertex | Build together, separating overlapping strips | If sewing cannot close the result or gives a nonmanifold result, try separate rounds in the preferred order and then the other order |
| All chains of one convexity | One round | No change of order |

A call made again by a local operation starts with the order it was built in, which its blends record, and takes this table where that order fails ([The calls built again](local-face-operations.md#the-calls-built-again)). Every new attempt starts with the same sharp Edges after subdivision. A successful first order takes precedence. If neither closes, report the original failure. The alternative at a Vertex costs at most one more pair of rounds and restores the saved World before building. No geometry from a failed attempt is reused.

The second round blends what the first left of each chain. Where Vertices divide a run into Edges is no part of its shape, so an Edge that the first round takes whole is missing without an error as long as another Edge of its chain is left, like the part taken from a longer Edge. A chain is consumed, and the operation fails with its first named Edge, only where nothing of any of its Edges is left.

The Edges of the second round are as sharp as any while the first is built. Where such an Edge goes on straight past the common Vertex, the convex rim of an overhang turning into the concave foot of the same wall, the support beside both has no Edge at the Vertex that ends the contact of the first round. The Face beyond the other support does: it caps the first round and grows along its cut with that support from the Vertex, as beside an Edge that no chain rounds. The second round ends at the Edge that grew. An Edge rounded in the same round has a band that meets the other one there and gives no such cap.

The [bosses over the rim of a disc](../kernel/parts/bugs/rounds-of-the-feet-of-bosses-that-hang-over-the-rim-of-their-disc.test.toml) show both rounds.

## Centre travel and controls

**Approved on 2026-12-17.**

A station is a centre, the parameters of both support contacts, the oriented tangent of the centre path and the derivatives of both contacts by distance along it. Regularity requires an oriented tangent of the common offsets, forward movement of the centre and the prescribed order of the contacts. March in the tangent direction using the existing predictor and corrector. Fit the guiding Curve through the stations in travel order. Scale the increasing parameter to the run's domain so the rest of the operation has finite bounds. The Curve determines the planes of the section solves. Both support constraints, the profile and their derivatives are evaluated anew in those planes.

| Evidence for the next stretch | Consequence of following the connected solution |
|---|---|
| An existing guide is regular and carries the same ordered sections | Keep it. The analytic forms and an ordered Edge coordinate are equivalent parameterizations, to be tested against independent continuation. |
| A constant ball has regular contacts and centre motion but its projection onto the Edge stalls, reverses or is not unique | Continue in the oriented tangent of the centre path. No later evaluation, trim, derivative, inversion or extension may require a monotone foot on the Edge. |
| A subdivision or seam of a support passes under a contact | Continue at the same section with the lifted parameters and orientation. Split the result there without restarting the branch search. |
| A different support or an end limits the solution | Carry both contacts to the first actual event and use the boundary walk. A genuine terminal section and a regular limit at a run-out bound the march. |
| A closed run returns to its original section | Close only with matching position, tangent, both contacts, orientation and winding. Crossing the plane of the start elsewhere does not close it. Use periodic data for the fit and its derivatives. |
| A control specifies an Edge place | Keep the [existing value and interpolation on the selected run](fillet-variable.md). A varying course requires one order-preserving correspondence through its controls. An ambiguous correspondence is unsupported until an explicit law is specified. Never reinterpret Edge fractions as centre fractions. |
| The section or occupied strip is proved to fold, cross its support, collapse or violate a size bound | Return the physical limit at the first violating station, except at a prescribed regular limit. A parameter singularity alone supplies no such proof. Where the offsets of both supports meet in a single point on a closed run, the path of the centres is that point and the round is its ball ([The ball that stands still on a closed run](#the-ball-that-stands-still-on-a-closed-run)). |
| No unique continuation, no error bound, exhausted search or loss of numerical resolution | Report the first unresolved interval and the responsible participants. Preserve the active side, last regular section and original error across all retries. |

The distinction between ordered and independent coordinates concerns evaluating the same connected set. Matching endpoints alone is insufficient. Verify the differential of the ordered parameterization along its usable intervals and the actual contacts at either end. A failed fit alone grants no permission to change the section, the policy at a wall or a variable law. Keep numerical failures distinct from capability, tolerance and geometric size failures. Reuse the current guide, continuation, framing and fitting implementations. A change of guide does not authorise a second section solver.

### Where a round on a circular Edge meets a flat wall

Consider a convex circular rim of radius R on the end of an extrusion, rounded at radius r. The outer contact follows the cylinder. On the flat end the inner contact follows a circle of radius R − r about the same axis. Let h be the distance from that axis to the plane of the adjoining wall.

If R − r exceeds h the inner circle can reach that plane. Trimming to the wall still requires a connected intersection through the band. At equality the intersection touches the inner circle. Below h no continuation of the inner contact around the circle can reach the plane. Ending at the original Vertex then leaves a gap between the last section, the wall and the flat end. A planar end Face closes that gap.

In the [round on a circular rim](../kernel/parts/bugs/close-a-round-whose-inner-circle-misses-the-wall.test.toml), R is 32.4442 mm and h is 26.2401 mm. The wall trims both contacts at [6.2 mm](../kernel/parts/bugs/trim-a-round-just-below-the-reach-of-the-end-wall.test.toml). The end Face is already necessary at [6.3 mm](../kernel/parts/bugs/close-a-round-just-beyond-the-reach-of-the-end-wall.test.toml) and persists at 13 mm.

### A rim past the terminal section

The guide can extend beyond its last Vertex while searching for a wall that bounds both sides of the Fillet. When that fails and one contact needs a section at the Vertex, use the same station on both sides. The interval at the far end of the extension may be outside the support or may already have returned to it. Its classification alone says nothing about the contact at the terminal station.

| Contact at the station | Closure |
|---|---|
| On an incident rim | Keep the rim in the section plane or grow the flush wall |
| Inside, with a later crossing on the extension | Use the interior contact if its link to the Vertex clears the rim. With both contacts free, the natural section through the centre must contain the Vertex |
| Outside, or the link runs along another Edge | Decline the free section |

The [single exit](../kernel/parts/bugs/round-to-the-section-before-a-late-crossing.test.toml) and the [return](../kernel/parts/bugs/round-to-the-section-before-a-return.test.toml) are two radii on the same pair of Edges beside a helical cut. The test reuses the crossing intervals and adds at most one containment check and one walk over the incident Edges per affected end.

### A terminal sphere past the Vertex

An oblique cut can put the centre of a corner sphere past the end of one incident Edge. The section must still place the centre and both contacts on the same sphere. Its direction into the band must clear every other active support.

| Station on the guide | Result |
| --- | --- |
| Between the Vertices | Trim the band to the station. |
| At or beyond its own Vertex | Continue the guide to the station and include the extension in the interval reserved on a periodic Curve. |
| At or beyond the opposite Vertex | Refuse the corner. |
| The occupied interval exhausts a previously open period | Refuse the extension before fitting contact Curves. |

The ordering and the interval check take constant time per Edge. The [notched rim](../kernel/parts/bugs/round-a-rim-across-a-helical-notch.test.toml) has four selected Edges and two such spheres. At a radius of 1 mm the first sphere needs about 0.32 mm of the circular guide past its Vertex.

### A ridge between corner spheres

A ridge joins two stations that share two supports. At each end its cross section belongs to the sphere at that station. Bound the cross section by the two contact PCurves evaluated at that end, expressed in the coordinates of the band. The two supports can have a different angle at each station. Even at constant radius the contact parameters from the first station need not describe the second. This takes two PCurve evaluations and two parameter conversions per end with no additional storage.

## Verification and cost

Begin with constant circular sections. For the oblique cylinder use both sides of r = R(1 − sin α), including R = 20 mm, α = 60°, r = 3 mm. At each section recover φ from the radial coordinates of the centre. Compare its position and both contacts with the analytic ellipse, then invert its section, check the sign of the motion, both sides of the seam, Face tangencies and the retained material. Repeat with the seam moved, the selection reversed and a split at the high tip. Exercise a regular correspondence and the independent march on the same input. Preserve the five-piece F43 run, the eight-piece ring, the tangent run-out and the existing variable controls.

For N accepted steps, B rejected steps and M fitting stations there are O(N + B) small constrained solves and O(M) evaluations besides adaptive subdivision. The periodic cubic fit and its storage are linear in N. Bound the total attempts and report the last usable interval on exhaustion. An exact analytic representation needs neither the sampled guide nor its station table. Compare section counts, solver counts, time and memory separately for ordinary and nearly singular inputs.

## Building the guide from the selected run

The [builder](../kernel/crates/geometric-algorithms/src/blend_build/guide.rs) checks that the foot of the centre is a local distance minimum in the Edge coordinate. On a regular solution, loss of a minimum at the high tip of the ellipse marks the loss of forward travel. If the ordinary construction fails, a constant ball between two Surface supports can use the independently marched centres. The guide changes the planes of the section solves. It leaves the profile and contact equations intact. An independent march must pass the same [fold check](../kernel/crates/geometry/src/blend_surface.rs) across the entire section at each fitted knot. The centre of a 3 mm ball on the inside of a 2 mm circular rim can traverse a circle of radius 1 mm beyond the axis. Orienting this circle along the Edge makes its contact on the mantle travel backwards. Reversing the guide would reverse the other contact. The fold check excludes that path for both the half turn and the complete turn. This check costs one section evaluation per knot on an independently guided roll. A failed second construction retains the earlier rejection; whether the supports prove a limit instead is decided where the chain of Edges is known ([below](#a-ball-too-large-for-its-support)). A varying course keeps its prescribed correspondence.

For an open run, solve for both terminal sections and clamp the interpolating cubic to the terminal tangents. For a closed run, march to the initial section, correct on its normal plane and require agreement of the centre, tangents and both contacts. Parameterize by cumulative chord length on the original interval. The periodic fit must reproduce the lifted contact parameters of the march. The winding comes from the high end of the solved interval even when the march ran backwards. For inversion on a closed band start from the nearest section of the entire guide to include both sides of the seam.

The [tests](../kernel/crates/geometric-algorithms/src/blend_build/guide_tests.rs) also exercise the independent construction where the Edge coordinate works. Moving the seam and reversing the exact ellipse preserve the sections. Splitting the original ellipse retains its terminal tangent planes. Fitting the Edge halves independently changes those planes enough to move one terminal section by 0.000029 mm. For that control the exact guide isolates the band fit from the endpoint error.

### A ball too large for its support

**Decided on 2026-12-19**, as a refinement of the table of [Centre travel and controls](#centre-travel-and-controls) approved on 2026-12-17: its row on a section proved to fold or to cross its support, applied where a chain of Edges meets that row. **Refined on 2026-12-25:** a ball that crosses a support at one place of the chain and fits at another is no limit but a fold ([When a blend is too big](blend-folds.md#when-a-blend-is-too-big)).

A ball that touches a support crosses it there when its radius exceeds a principal radius of curvature of the support on that side. The offset of the support by the radius is then turned inside out. The centre stands still where the offset meets the centre of curvature and turns back beyond it, so a march by the travel of the centre ends there with a numerical error, or steps over the place where the ball crosses the support only along a short stretch. The contact moves on.

**Rule.** Once no construction builds the band, a place where the supports alone prove that the ball crosses one of them is the physical limit where the ball fits at no other place of the run and nothing but the run itself ends the band. Everywhere else the first rejection stays. The proof needs only the supports, the cross section and the Edge; what else ends the band is known only where the chain of Edges is known. So [the guide](../kernel/crates/geometric-algorithms/src/blend_build/guide.rs) tells on request where the ball crosses a support and whether it fits somewhere on the run (`BlendSurface::ball_along`), the constructions keep their first rejection, and [the tracer](../kernel/crates/operations/src/blend/trace.rs) decides once its last try has failed. A closed chain, whose last Edge continues into its first, on which the blend runs out nowhere, has no end: nothing but its run ends the band, whether the chain is one Edge or several. There the tracer asks the failing Edge and then the others in the order of the chain, and the first proved place is the limit where the ball fits nowhere on any of them. On any other chain an end, a run-out or a neighbouring band may end the band before that place. A rim drawn as two arcs is a closed chain of two Edges. A ball beyond a centre of curvature belongs to the Edge beside its contact on the support it crosses, so the walks of both Edges together prove what the walk of the rim of one Edge proves, however the rim is divided and wherever it starts. That a ball crosses a support beyond a centre of curvature concerns the Surface of the support, not where the Face on it ends; that it fits nowhere is asked of all Faces beside the chain, by the distance of its centre from them. The walk of a ball many times larger than a rod does not come around the rim, since its contacts lie beside a part of it only: there the same is asked of balls each half as large as the one before, until one tells it. A ball that fits holds a smaller ball that touches one support where it does, and rolled towards the Edges that one meets the other support before it comes to them; so where a smaller ball fits nowhere, the larger one does not either. A band that is built and folds is a limit as before ([Centre travel and controls](#centre-travel-and-controls)).

| Evidence once no construction builds the band | Result |
|---|---|
| Closed chain without a run-out, the ball lies beyond a centre of curvature of a support at a place of it and crosses a Face beside the chain at every place | The physical limit, at the place of the Edge beside that contact |
| The same, and the ball fits at another place of the chain, or it is not proven that it does not | A fold, `Blend.Unsupported.Fold`, at that Edge |
| Closed chain without a run-out, the ball lies at a centre of curvature within the linear resolution | No proof: the ball just fits and stands still. Where the offset of that support collapses to a curve that the other offset meets in one point, the round is that ball ([below](#the-ball-that-stands-still-on-a-closed-run)); elsewhere the first rejection stays |
| Closed chain without a run-out, no proof | The first rejection |
| Any other chain | The first rejection. An end, a run-out or a neighbouring band may end the band before the proved place |

All rows follow from the rule: only the first has both a proof and nothing else that ends the band.

**The proof.** The guide follows the ball by the travel of a contact point, which stays regular where the centre stands still at a centre of curvature. A proof must not depend on where an Edge starts, how the run is divided into Edges, or which support is the left one, so its seed must exist wherever the ball does. The seed of a march, a ball whose centre lies in the normal plane of the Edge at its start, does not: on a rod whose circle of radius R lies at the angle α from the normal of its path, the centre of the ball of radius r at the angle φ from the plane of the path leaves that plane by about r tan α |sin φ|, and beyond |R − r| no centre lies in it. A contact that goes around the run with the ball crosses every normal plane of the Edge. So the seed is the first ball along the Edge whose contact on the left support, or where there is none on the right one, lies in the normal plane of the Edge at a place, tried from the start of the Edge on a step of a march apart: where the ball or the Edge turns by the target angle of a march, whichever turns faster, so that the normal planes at two places tried turn by about that angle at most. The contacts of a ball many times the radius of a rod lie far along its wall, across the rim from a window of its normal planes only, which narrows as the ball grows: about 3/72 of a turn for 90 mm on the rod with tan α = 1 and 1/72 for 212 mm. Places a tenth of the radius apart, 9 to 21 mm on a rim of about 47 mm, missed that window from many starts; places 0.1 rad of the rim apart find it from 24 starts with either support on the left, on the rods with tan α = 1, 1/2 and 1/4 up to 300 mm and on (0, 20), (20, 30) and its mirror image up to 212 mm. A narrower window lies between two places tried, and there nothing is proved. At each place the ball is grown from the Edge by continuation in the radius as the first section of a march is, with the contact point held in the plane instead of the centre. The continuation doubles the radius and halves a step that Newton does not solve, as a march halves a step that does not follow; the first section of a march grows by the same continuation. Two places a step apart have their balls next to each other, as two sections of a march have, and the radius at which the ball stops existing moves little between them: on the two failing parts measured below, by less than 2⁻¹⁰ of the radius at 63 % of neighbouring places and by less than 2⁻⁵ at 90 %. So the continuation at a further place starts from the largest ball of the place before, solved there at its radius or, where Newton does not solve it, at radii a doubling way of 2⁻¹⁰, 2⁻⁹, … below it, and grows on from there; where none of those is solved, it grows from the Edge. Where that reaches the full radius, the ball is grown from the Edge there, and only such a ball is a seed, as the first section of the round is. The two continuations may part. The one from the Edge doubles its steps and may reach the full radius in one step over a radius at which the short steps from the largest ball are refused; on a ring of eight changes of support at 10 mm it does so from 0.5 to the full radius where the steps from 0.655 stop at 0.72. While the ball of the place before is solved, at its radius or below, the search does not grow from the Edge unless the continuation from that ball reaches the full radius. So where the two part over a stretch of places, it finds a seed only past that stretch, and none where they part over the whole part of the run that has balls. In the scan of 2484 rounds below the seed moved in 6 and no outcome changed. On the rods with tan α = 1 and 2 with their rims drawn as unequal arcs, though, the review found nine rounds of 300, 450 and 600 mm, 40 to 80 times the radius of the rod, that were too big with a growth from the Edge at every place and are unresolved with it: the window of the ball lies within such a stretch. Growing the ball at the start alone, with the plane turned across the travel of the contact, does not replace the places: within the domain of the wall the balls of a large radius form an arc, not a ring, and from a start in the plane of the path of the rod (0, 20), (20, 30) the contact of the growing ball runs down the wall to its end, which it reaches at a radius of 15.2 mm.

With a contact point held in a plane across its travel, the system of the section gives the motion of the unknowns per length of travel. Where the ball reaches a centre of curvature of one support, the centre stands still, and so does the contact on the other support, while the contact on that support moves on. A walk by the travel of the contact on the other support steps over the balls beyond that centre: walked by the contact on the plane, the rod with tan α = 1 rounded at its start left 3.75003 to 3.751 mm unresolved, rounded at its end, where the supports come in the other order, too big. So at each station the walk follows the contact on the support whose offset the ball shrinks most, the one with the least stretch, and keeps the contact it follows where both stretches agree within their resolution. Whichever support the ball outgrows, the walk follows the contact on it there, and the order of the supports does not matter wherever the parameters of both are regular along the walk; across the pole of a sphere they are not (see the open dome below). At each station the walk asks both supports. It follows the least stretch of their offsets, 1 − r κ for the principal curvature κ that shrinks an offset most (`Principal::stretch`). It is 0 where the ball reaches a centre of curvature and negative beyond. The walk steps by r times the target angle of a march while the stretch falls or stays level. Where it rises after it fell, its least value lies within the last two steps, which the walk narrows down to 2⁻¹⁰ of the first step before it goes on. About its least value the stretch changes to the second order only. So a station within 2⁻¹⁰ of 0.1 r of it, 0.0007 mm for r = 7.5 mm, misses that value by far less than the linear resolution, however short the stretch of the contact beyond the centre is. At the first station beyond a centre at the linear resolution (`Principal::side_of_centre`) the walk bisects back to the first contact beyond it. The walk judges the rise on the smaller stretch of the two supports, so a least value of one support between two stations is hidden where the stretch of the other lies lower at both, within what that least value rises over a step, about s″ h² / 8 for the step h. That is a thousandth or less on the rods, so the other support would itself have to lie within a thousandth of a centre of curvature. This limit follows from the code; no part tried meets it.

The place of a station is the foot of its contact on the Edge found from the place of the station before, so that it stays on the branch of the Edge that the walk is on, also where another stretch of the Edge comes nearer, as at the tips of a slender ellipse. A station belongs to the run where the place of the contact it follows lies in the range, however far the run turns; for a ball beyond a centre that is its contact on the support it crosses, which so crosses that support beside the run. The normal planes at the ends of an arc of more than a half turn cut off part of the arc and its own start: bounded by them, the arcs of 300°, 270° and 240° of a rim divided unequally proved nothing at 7.4995 mm. So the contact lies past an open run only where its foot is an end of the run and it lies beyond the normal plane there. The walk has covered an open run where its contact leaves the run after it was on it, and any run where it comes back to its seed, told by the contact points. Where the contact of the seed lies past the run, as the contact on the wall of a ball four times the radius of the rod lies across the rim from a seed on the plane, the walk goes on through balls beyond a centre that lie past the run until its contact enters it. On an open run, where the walk finds nothing ahead, it also goes back from the seed. Beside an end of an open run, at a Vertex of the chain, the contact the walk follows may change sides from one station to the next, and its place may leave the run and come back; the walk ends where it first leaves, and a ball beyond a centre beside the rest of the run stays unproved there. This limit too follows from the code and is not measured. A foot that Newton does not find, which is then the nearest point over the range and may lie on another stretch of the Edge, so moves only the place reported, never the proof or the end of a walk. The place of the Edge beside the contact of the first ball beyond a centre on the run that the walk meets is the proved place, the first violating station of the approved row. A walk tries as many steps as a march for every as many steps of 0.1 r as the run is long, so that it goes around a long run, as the rim of an ellipse of 40 by 2 mm, more than 500 radii of 0.3 mm. A walk whose steps have to be much shorter over much of the run ends before it covers it and proves nothing.

Since only the tracer asks, and only on a closed chain whose round has failed, the proof costs nothing on a round that builds or on an open chain. It costs most where no ball of the full radius exists along the run, and there the search for a seed is all of it: every place on both supports, on every Edge of the chain, on every run of the Fillet (see the open proof on each try below). The ball need not stop existing at the smallest radii there. On the ring below it grows to 0.26 of the full radius at every place, and on the other part to 0.45 to 0.82, where Newton stops converging at a regular Jacobian, not at a fold; so no proof at the smallest radius bounds the search. A continuation from the Edge at such a place takes the steps up to that radius and up to three solves for each halving back to 2⁻¹⁰, some 24 Newton solves on these parts, of which those that do not converge take the most steps. Following the largest ball of the place before takes about three, one of them refused, where the radius at which the ball stops moves by less than 2⁻¹⁰ to the next place. At most it takes about 5 K + 3 = 53 with K = 10, so an Edge of 1024 places costs at most about 108,000 Newton solves on its two supports. Measured on whole parts with the build of the tests, alone on the machine, three runs each:

| Round | Main | Each place grown from the Edge | Following the largest ball | Newton steps of the Fillet |
|---|---:|---:|---:|---|
| The outer rim of a cut SubD ring notched over its inner rim, 5 mm, unresolved on all three | 9.1 ms | 734 ms | 226 ms | 74, 59,501, 18,276 |
| Report 231346, the ball two smooth edges beyond the face of its edge, 10 mm, unresolved on all three | 66 ms | 1008 ms | 283 ms | 3451, 235,402, 60,013 |
| The rim of a bore of 2.388 mm in a SubD wall, four Edges, 2 mm, unresolved on all three | 288 ms | 307 ms | 291 ms | 15,611, 16,833, 16,833 |
| The rod (0, 20), (20, 30) drawn on the Right plane, 90 mm, too big from unresolved | 17.8 ms | 52 ms | 36 ms | |
| The rod with tan α = 1 drawn on the Right plane, 60 mm, too big from unresolved | 0.5 ms | 32 ms | 20.5 ms | |
| The rim of the reported rod drawn as arcs of 300 and 60 degrees, 7.5 mm, too big from unresolved | 1.5 ms | 13.9 ms | 13.9 ms | |
| The reported rod drawn on the Right plane, 7.5 mm, too big from unresolved | 0.9 ms | 8.6 ms | 8.7 ms | |

These times are of the walk that ended at the first place where the ball crosses. To tell a ball that fits nowhere from one that fits somewhere, the walk goes on around the rim until a ball fits. The features of the five part tests of oblique rods take 12 to 46 ms with it, 5 to 33 ms without, each the least of nine runs on a busy machine.

Around the bore the seeds are found at once and the walks prove nothing, since there the ball crosses the wall away from its contacts, which no curvature at a contact shows. For a ball many times the radius of a rod the places before the window of its contacts take most of the proof. Over the 621 part tests with a Fillet, with the last one at 2, 5, 10 and 20 mm, 2484 rounds: 59 go from unresolved on main to too big and no other outcome changes; following the largest ball changes none. The 120 rounds unresolved on all three take 1.48 million Newton steps on main, 2.12 million with each place grown from the Edge and 1.82 million following the largest ball, and 12.9, 28.1 and 20.1 million evaluations of surfaces. The largest increase left is on a ring of eight changes of support at 10 mm, from 664 Newton steps to 18,056.

**Oblique rods.** A Sweep carries its profile rigidly. Where the path leaves the plane of a circle of radius R at the angle α from its normal, the section across the path is an ellipse with the half axes R and R cos α. Its least radius of curvature, R cos² α along a straight path, is the largest radius with a regular ring of contacts. Above it the ball crosses the wall where that bends most and still fits along its flat sides, up to about R cos α: a fold ([When a blend is too big](blend-folds.md#when-a-blend-is-too-big)). No ball above R cos α fits inside such a wall at all: too big. The curvature of the path lowers the limit slightly. A path through points with natural ends rarely leaves its profile at a right angle, so a rod can refuse a round of its nominal radius although it looks straight.

The limits below follow from the principal curvatures of the wall along the ring of contacts, computed from the motion of the Sweep without the kernel. All rods have R = 7.5 mm and run along the spline with natural ends through (0, 0) and the two points given. All lengths are in mm.

| Path | α in degrees | R cos² α | Limit | R cos α | Largest tried that builds | Refused as a fold | Refused as too big |
|---|---:|---:|---:|---:|---:|---:|---:|
| (2, 20), (12, 40), the reported rod | 0.508 | 7.499410 | 7.499408 | 7.499705 | 7.4993 | 7.499428, 7.499557 | 7.5 to 225 |
| (2, 20), (22, 36) | 4.526 | 7.453294 | 7.453045 | 7.476612 | 7.448294 | 7.453065 to 7.475612 | 7.477612 to 225 |
| (0, 20), (20, 30) | 11.516 | 7.201079 | 7.197910 | 7.349017 | 7.181079 | 7.197930 to 7.350017 | 7.5 to 225 |
| (5, 20), (10, 40), straight | 14.036 | 7.058824 | 7.058823 | 7.276076 | 7.02 | 7.058843 to 7.275076 | 7.277076 to 225 |

The last two columns name the least and the greatest radius tried with that result. On the straight rod the two refusals part at R cos α, tried 0.001 mm on either side of it. On the third rod, whose path bends, 0.001 mm above it is still called a fold: the weaker claim. With their paths drawn on the Right plane the four rods give the same at the radius in the middle between the limit and R cos α, a fold, and at 7.5, 60 and 225 mm, too big.

Both refusals begin with the proof that the ball crosses the wall at a place of the rim. The smallest radius tried with that proof lies 0.00002 mm, twice the linear resolution, above the limit. Every radius tried above it is proven to cross, from there up to 225 mm on all four rods, also 7.05888, 7.0589, 7.0590 and 7.05902 on the straight oblique rod, where the ball crosses the wall only along a stretch shorter than a step of the walk. So it is at every radius tried above the limit, up to 300 mm, wherever the rim starts and however it is divided, but for the rims of unequal arcs below: on the reported rod with its path drawn on the Right plane, whose rim starts a quarter turn from the plane of the path, from 7.499428 up; on its rim drawn as two half arcs turned by 0, 10, 20, 30, 36, 40, 45, 60, 90 and 135 degrees from those whose middles lie across the plane of the path, from 7.499428 or 7.4995 up; and on straight rods with tan α = 1/2, limit 6, and tan α = 1, limit 3.75, from 6.05 and 3.8 up, where 5.5 and 3.25 build. So it is on the rim of the reported rod drawn as arcs of 300 and 60 degrees with the Vertices at ±30 degrees from the plane of the path, of 270 and 90 at ±45, of 240 and 120 at ±60, of 200 and 160 at 80 and 280, of 300 and 60 at 120 and 60, and of 60 and 300 at 30 and 90 degrees, from 7.4995 up, where 7.4993 fails as unresolved; at the start of the rods instead of their end, where the cap and the wall come in the other order, the reported rod from 7.499428, the rod with tan α = 1/4 from 7.058843 and the rod with tan α = 1 from 3.75003 up, where 7.4993, 7.0, 3.25 and 3.7 build; and with their paths drawn on the Right plane, the rods with tan α = 1 at 60, 90 and 120 mm, tan α = 1/2 at 150, 187.5 and 225, tan α = 1/4 at 180, 212 and 240, and (0, 20), (20, 30) and its mirror image at 90, 120 and 150. At unit level the whole rim proves every radius tried above the limit of the rods with tan α = 1/4 and 1 from 12 starts, with either support on the left, and so does at least one part of the rim divided in two at ten places, up to arcs of 300 degrees, from six starts; balls many times the radius of the rod are proved from 12 starts with either support on the left. Every radius tried that builds lies below the limit, and so does every one that fails as unresolved, but for nine of 300, 450 and 600 mm on the rods with tan α = 1 and 2 with their rims drawn as unequal arcs, where the search for a seed passes the window of the ball (the proof, above).

**Open: the last stretch below the limit.** Between the largest radius that builds and the limit the ball exists and the calculation fails, so the rejection stays. On the rod along (0, 0), (2, 20), (22, 36) with natural ends the limit is 7.4530 mm; 7.448 builds and 7.45 stalls in the fit where the contact turns fastest. On the straight oblique rod with tan α = 1/4 the limit is 7.0588 mm; 7.02 builds, 7.0 and 7.0388 stall in the same way. On the straight rod without tilt 7.4999 builds. At 7.49999 the centres run around a circle of 0.00001 mm, whose tangent the march cannot compare at the lever of the ball, and it exhausts its steps.

**Open: the construction depends on the seam.** Below the limit, where the ball exists and only the construction of the band fails, the first rejection stays, and whether the band is built depends on where the rim starts and how it is divided. On the reported rod 7.4993 mm builds on the rim of one Edge drawn on the Front plane, whose rim starts in the plane of the path, at its end and at its start, and fails as unresolved with the path drawn on the Right plane and on every rim of two arcs tried, equal or not; 7.48 fails as unresolved on the Right plane too. That remains to be traced in the march.

**Open: a dome whose pole lies in the band.** The solver takes a sphere in a frame whose poles lie off the band only where it can measure the band, and it measures it only beside a support with a signed distance in closed form ([the frames](../kernel/crates/geometric-algorithms/src/blend_build/frames.rs)). Beside a swept wall the sphere keeps the frame it is given. A ball just above the limit of a rod touches a revolved dome near its pole, which lies on the axis of the rim. The continuation of the seed, whose bounds end short of the pole, reaches its contact past the pole in the parameters, and the bounds about that contact start every step of the walk on the pole, where the system of the section is empty. So on the straight rods with tan α = 1/20 and 1/10 under a dome of 9 mm, from limit + 0.0001 to + 0.01 mm, and to + 0.06 mm on 1/10, the whole rim proves from 5 of 8 starts with the wall as the left support and from 6 of 8 with the dome; the misses stay unresolved, as on main. With the axis of the sphere turned across the rod, and under domes of 12 and 20 mm with their poles on the axis, every start proves in both orders. Measuring the band numerically beside such a support would change the frame of the construction too, for every round of a sphere beside a support without a signed distance in closed form: that is a cause of its own.

**Open: the proof on each try of a Fillet.** Where the first run of the blend fails, the Fillet feature runs it again with other overflow policies and, where an older round may be in the way, rebuilds that round, up to five runs in all and three on both failing parts measured below, and each run that fails as unresolved on a closed chain proves anew. The proof depends only on the supports, the section and the Edge, which all runs share. Keeping it across them needs a memo across the runs of the operation, which the operations do not carry.

### The ball that stands still on a closed run

**Decided on 2026-12-19, built on 2026-12-20.** It changes the row of the table of [Centre travel and controls](#centre-travel-and-controls) on a collapse, which returned a limit: where the offsets of both supports meet in a single point, the round is that ball.

**Rule.** The Surface of a round is the envelope of its balls. Where the path of the centres is a point, the envelope is the ball itself: the round is the part of that Sphere bounded by the curves in which it touches its supports, and a support it touches in a point lies whole in the strip. Whether the path is a point follows from the offsets of the supports alone: the offset of one support collapses to a curve and meets the offset of the other in one point.

The half sphere at the end of a rod is such a ball, on a rod along an arc, along a spline that leaves its profile at a right angle and on a Cylinder cut obliquely or capped by a curved end as well as where the Edge is a Circle and both supports are Surfaces of revolution about its axis. Beside earlier rounds, where a joined round ends at the ball, the corner of those rounds is the same ball on an open run (`standing_corner` in the [tracer](../kernel/crates/operations/src/blend/trace.rs)).

| Path of the centres | Touches its supports | Result | Today |
|---|---|---|---|
| a point, closed run | one in a closed curve, the other in a point inside its Face | the part of the Sphere beyond the curve; the Face with the point is consumed | built, with and without a common axis |
| a point, closed run | both in closed curves | the zone of the Sphere between them | built, with and without a common axis |
| a point, closed run | both in points | nothing bounds the ball: `ConsumesBody` | the same |
| a point, closed run | in a point outside its Face, or on its boundary | the rule of the overflow decides, as for a contact curve; `Unsupported.Ring` until then | `Unsupported.Ring` |
| a point, open run | arcs between two joined bands | the corner of those bands | beside earlier rounds only |
| shorter than the linear resolution | as a point | as a point, by the bound of `ON_AXIS` that the folded form uses | as a point, with and without a common axis |

The column Today was run. The first row on the rods along the spline through (0, 0), (2, 20) and (12, 40), along the spline through (0, 0), (2, 20) and (22, 36), along the spline through (0, 0), (6, 18) and (−4, 36) that bends one way and then the other, along the straight spline through (0, 0), (0, 20) and (0, 40), at both ends, along quarter circles of radius 30 (R = 7.5) and 50 (R = 10) and a half circle of radius 40, on the Cylinder of radius 20 cut at 30°, 45°, 60° and 75°, and on that Cylinder capped by a Cylinder of radius 92.5 that bulges 5 out of it or into it and by a Cylinder of radius 65 that bulges 10 out of the cut at 30°, whose Edge is an intersection curve with no angle for its parameter: every volume and area is the one of Pappus below. The second row on a rod of radius 10 with a cone tip of height 10 on its axis, rounded with 10, the zone between the circle across the rod and the circle on the cone (10344.929 mm³), and off a common axis on that rod with a cone tip of half angle 45° whose axis leans 20° from the axis of the rod and crosses it 60 from the base, 10√2 short of the apex (21070.997 mm³): a ball touches a support in a circle where its offset collapses through the centre, and also where the support is a Surface of revolution about an axis through the centre, as the ball inside a cone about its axis touches it. The third row on a hemisphere of radius 15 rounded with 7.5. The fourth on a tube of radius 20 with a bore of 10, cut at 0°, 15° and 30°: the ball touches the end on the axis, 5.18 from it and on the rim of the bore. Cut at 60°, the ball touches the end inside its Face 17.3 from the axis but crosses the bore, a Face it does not touch, and the round fails as `Unclosed`; that is no row of this table. The fifth row keeps the part tests of `standing_corner`. The sixth on the rod and the quarter circle rounded with 7.499996 and the Cylinder with 19.999996.

**How it is built.** One rule decides the collapse: `Surface::offset_spine` gives the curve onto which the offset of a Surface by a radius collapses, the axis of a Cylinder, the middle circle of a Torus, the spine of a Sweep of a Circle across it and about it, the curve of the centres of a blend Surface of circles (`BlendSurface::spine`: a line over a straight Edge, otherwise the quintic pieces of its fit put together, exact on the fit), where the radius differs by `ON_AXIS` at most. The tracer reads the rounds under a standing ball from it as well. `StandingBall::between` finds the centre where that curve meets the offset of the other support, by Newton along the curve, and the touches. On the collapsing support it is the circle across the curve (`circle_across`, which the tracer uses for those rounds too). On the other one it is its own circle across where its offset collapses through the centre too, the circle about its axis where it is a Surface of revolution about an axis through the centre, and the foot of the centre only where the support bends less than the ball there in every direction; any other foot is refused, since there the ball touches along a curve it does not know or crosses the support. `Blended::standing` is the Sphere of that ball turned about the axis through its centre and its touch in a point (where both are circles, the axis of the left one). u is the parameter of the Edge with its period read as a whole turn about that axis, since an intersection curve has no angle for a parameter, counted so that the half plane at the start of the Edge holds the point of the Edge there. The cross section at u is the meridian in that half plane; it ends at the pole on a touch in a point and where it crosses the circle on a touch in a circle, so that place moves with u (`Blended::contact_places_at`). The consumers that mean the cross section at u ask for that place: the rims of corners, the cross curves at the ends of a band, the sections at joints, the check of a recorded round and the trace. Whether the band folds over the axis and where it crosses it are read at the reference, since each circle of the ball goes once around the axis and no cross section reaches it but at a touch in a point, its pole. The Edge is read in the same half plane (`Blended::edge_point`, `edge_derivative`, `edge_length`), and the contact curve along a circle is fitted over the period on the Sphere and on the support. The folding builds the same Sphere with a common axis, whose u is the angle of the Circle of the Edge, with the closed forms of before. Off a common axis the folding tries this blend where no common axis folds the Edge, on a whole closed Edge whose supports are Surfaces and whose section is a ball of one radius.

The consumers ask for the touches (`Blended::touch`), by one rule: a contact on the axis of the turn, within `ON_AXIS`, is a touch in a point, the pole of the old form; off the axis a ball that stands still touches in its circle; every other side has a contact curve. That reads the loops of a ring, the strip of a consumed Face, the kept seed of an overflow and the contact of a pole. The clearance of the band against its supports holds for every section where all lie on the one ball, without the support keeping its shape under the turn; one section proves all only where the symmetry carries the sections onto each other (`Blended::carried_by_symmetry`), which off a common axis it does not.

`standing_corner` is the same ball on an open run but not a blend of two touches: it touches every round under it in a circle and every support of the joined blends in a point, and its boundary is the cross curves of those blends, so it stays the corner face of the sheet, with its centre and its circles from the same collapse: `StandingBall::between` finds the centre on the Edge under the ball, whatever curve the older round runs along. A ball smaller than the older round by more than `ON_AXIS` rolls a short way on it instead, and just below its radius that way is too short for a band: on the [plate with a countersink](../kernel/parts/bugs/round-an-upright-edge-up-to-an-earlier-round-of-a-countersink.test.toml), whose older round has the radius 1, 0.99 builds and 0.999 fails with `NoSection`. A larger ball does not fit on the older round. A closed run over several Edges keeps its first rejection: the ranges of its Edges at the joints would have to be read in the angle about the axis.

**References for the tests.** With the length s of the path up to the centre of the ball, the volume is π R² s + 2π R³ / 3 and the area 2π R s + 3π R² (Pappus), for every path that leaves its profile at a right angle. The kernel approaches these values from below the full radius:

| Rod, R in mm | Radius | Volume in mm³ | Half sphere in mm³ |
|---|---:|---:|---:|
| along the spline above, derivative (0, 45) at its start, 7.5 | 7.4999 | 7085.500 | 7085.490 |
| along a quarter circle of radius 30 mm, 7.5 | 7.4999 | 7871.494 | 7871.483 |
| cylinder cut at 60 degrees at 200 mm, 20 | 19.99 | 217847.523 | 217817.091 |

The kernel builds the half sphere at the full radius with the values of the last column; the part tests named `half-sphere-…` under `kernel/parts/fillet` hold them, each checked against Pappus with the length of the path from the spline, the arc, the cut or the curved end alone. The zones of the second row, named `zone-of-a-sphere-…`, are checked against the zone of the Sphere and the cone above it.
### Independent volume check

For the cylinder of radius R = 20 mm, H = 200 mm, let a = R − r, n = (sin α, 0, cos α), d = (cos φ, sin φ, 0) and C the centre given below. Let D run along the unit great circle from d to n through angle θ and v = |C′| with primes denoting derivatives by φ. The divergence theorem gives three times the volume as

    2π R² (H − r / cos α) + π a² H + ∫∫ r (v − r C″ · D / v) (C · D + r) dθ dφ.

The first two terms are the remaining cylinder wall and the plane. The base has zero flux. The last term integrates the band over 0 ≤ φ ≤ 2π and 0 ≤ θ ≤ acos(d · n). This uses only the input dimensions.

At 30°, 45°, 59°, 60°, 61°, 65°, 68°, 70° and 75° use r = 2 mm, R(1 − sin α) and 3 mm. Seven of the 27 built before independent continuation. All 27 now build. The largest absolute difference from numerical quadrature is 0.000247 mm³. At 60° the three reference volumes are 250936.99212089, 250630.38775029 and 250455.88153176 mm³. The [solid sweep](../kernel/crates/testing/tests/sweeps.rs) checks all three and the four remaining Faces. Shifts of a terminal section induced by a change of support still need separate tracing.

## Rounds between overlapping lobes

A solid can be the union of two lobes with one common support. Each exposed rim runs between the ends of the same concave Edge. Two equal balls rolling on the convex rims can remove the neck of the common Face. The contact curves then cease to bound a connected Face. The two bands must cut each other along a ridge.

| Geometry at the ends of the selected rims | Construction |
|---|---|
| The usual end walls or a previous round close the bands | Keep the result of the ordinary chain construction. |
| The rims lie on the same pair of supports with a cut between their ends | Where the cut interrupts a continuous rim, restore the rim and intersect the round with the original solid. |
| The two rims and their common concave Edge bound three two-sided Faces | If ordinary closure fails and the overflow policy allows continuation, restore both lobes. Round each closed rim and unite the results. |
| A lobe cannot be restored or the rounded lobes fail to meet at a ridge | Preserve the failure of the original construction. |

The [two-rim construction](../kernel/crates/operations/src/blend/rims.rs) visits the selected Edges in ID order. It patches away each outside Face in turn. Before rounding, it unites copies of the lobes and checks that the original supports and their boundaries are recovered. This excludes a continuation on a different branch. Each lobe receives the original rim's section and name through the whole continuation. The union keeps the exposed parts and cuts both bands at the same intersection. The result must be one solid with a single Shell, a shared ridge, disjoint Loop interiors along each boundary and no crossing Faces. All work takes place in trial Worlds. The original Body retains its identity when the new Shell replaces its old one.

This adds two small patches, two solid unions, two closed rounds and a crossing check only after the failed ordinary arrangements. The Worlds share unchanged arena leaves. The [cut spheres](../kernel/parts/bugs/round-of-two-spheres-cut-by-a-revolved-arc-r18.test.toml) retain a connected common Face at 17 mm. At 17.5, 18 and 21 mm the two portions survive on opposite sides of the ridge. Reversing the selection preserves the names and material.

## Measurements

The offset marcher alone reaches both halves of the oblique ellipse at the three requested radii. With the cylinder axis along z and the cutting plane through (0, 0, H) with normal (sin α, 0, cos α), the centre has radial component (R − r)(cos φ, sin φ, 0) and height H − ((R − r) cos φ sin α + r) / cos α. The contact offsets from that centre are the radial unit vector and the plane normal, each scaled by r. Neither formula requires an Edge foot.

At the high tip the signed centre speed per radian of the Edge is R − r / (1 − sin α). At R = 20 mm and α = 60° the three measurements are +5.07180, 0 and −2.39230 mm per radian for r = 2, 2.67949… and 3 mm. The independent marches from φ = 0 and π/4 each reach the opposite meridian in both directions. Each step advances along the preceding oriented tangent. The test checks the centre, both contacts and their unit-travel derivatives at every accepted node against the ellipse. The position errors and the velocity errors scaled by R − r are within linear resolution.

This establishes continuation from an exact section. The following test isolates the rest of the fit from the selection of that section.

### The ball and the section frame

The [independent march](../kernel/crates/geometric-algorithms/src/blend_build/guide.rs) uses the radius that determines both support offsets. A [conic](conic-fillet.md#principle) and a circular section with the same radius share this march. A constant width gives no such radius. The separate tests for a spherical corner and the tube equations continue to require a circular arc.

At the terminal station reconstruct both centres from the unrolled support parameters, the signed radius and the two normals. Each must agree with the marched centre, and each lift must agree with its own limit. The origin of the conic frame is the chord midpoint and generally differs from the rolling centre. The terminal check costs one evaluation of both offsets with constant storage.

The [comparison](../kernel/crates/geometric-algorithms/src/blend_build/conic_tests.rs) uses the ellipse for R = 20 mm, α = 60° and r = 3 mm. At 65 stations both profiles reproduce the analytic centre, both contacts and their fitted images. The material test then distinguishes the sections delivered between those contacts.

### Delivering two open halves on the analytic guide

Supply the centre ellipse above directly to the [existing spine construction](../kernel/crates/geometric-algorithms/src/blend_build/guide_tests.rs). Fit the original rim independently as two open half ellipses, in the angular coordinate of the Edge. Seed each half first from one end, then from the other. The signed speed of the Edge projection has no role in the plane of a section. In particular with a seam at π/4 the high tip lies inside a fit. The seam at zero places it at the split.

All 24 combinations of radius, seam, half and start deliver both springs. At 33 stations on each fit the centre and both contacts agree with the exact positions to linear resolution. The test checks the solved section and the fitted Surface separately. The sine of each contact angle times the ball radius meets the same bound. At five equally spaced angles including the two springs, the distance from the fitted point to the analytic centre differs from the radius by at most the fitting accuracy. Inverting each of these 3960 points on its own half recovers a station within linear resolution along the ellipse, measured by chord distance.

The knot test finds no backward motion. The [tube check](../kernel/crates/geometry/src/blend_surface/tube.rs) covers each complete half against its own centres. The signed clearance bound covers the entire circle at every parameter of both halves against both supports to linear resolution.
At the split and at the seam compare the fitted Surfaces at their respective end parameters. Use the same [tangent-plane check](fillet-curvature.md#tangency-across-the-shared-section) as for two G2 pieces. This covers the full transverse circle at the join and uses the longitudinal span on each side to determine the lever. The [combined normal bounds](fillet-curvature.md#contacts-between-stations) take 512 differential intervals at each join, for every radius, seam and starting end. With the direct difference alone the same comparisons took 5905 to 8192 intervals per join.

These are checks on fitted Surfaces before trimming. Selecting the branch from an Edge alone, fitting its periodic guide and carrying that coordinate through the delivered Body remain open.

### Eight open pieces in one ring

The last Fillet of `fillet-ring-over-rounds` is one closed chain of eight Edges. Enabling independent travel for a periodic Edge alone leaves the original failure at 4.4524584 on Edge 125. Allowing an open interval to use its two terminal sections recovers the ring. At 1 mm it leaves 13279.67132412 mm³ and 4023.12701305 mm². The earlier values were 13279.67131610 mm³ and 4023.12701158 mm². All eight choices of the first Edge give the same volume at 1 mm. At 0.5, 0.9, 1, 1.1 and 1.5 mm, the 30 Faces and the respective volumes agree between the explicit order, its reversal and propagation from one pick.

The control where a tangent continuation folds and must stay outside the chain yields the same Body. The last Fillet uses 486 section evaluations instead of 1389, 5694 Newton solves instead of 7500 and no matrix rounds instead of 144. The median time over 24 alternating pairs with one worker was 31.2 ms, previously 34.1 ms. Only changed counters of that Fillet were updated.

### Pivot between two straight runs

The five-piece run in F43 alternates three straight sections with two mirror-image turns over rounds of radius 8 mm. The first refusal on the upper turn occurs in the plane normal to the selected Edge at its start. The radius continuation reaches 3.98 mm there before Newton fails at 7.96 mm. The geometrical limit of **that plane** can be computed without solving the section.

Use the original coordinates and the upper turn. Let L = 40 − 16/√3 in mm, a = 8 − r and h = L − r/√3. The axis of the older round points along (1, √3, −1)/√5 and meets the offset of the flat support at (−h, r, h). The centre runs through

    C(θ) = (−h, r, h) + a (−√(5/6) cos θ + sin θ / √2, 0, √(5/6) cos θ + sin θ / √2).

The meeting normals of the straight walls give sin θ = ±√(3/8) with cos θ positive. The normal plane at the start of the selected Edge requires z = 40 − 4√3. Even on the whole ellipse, z is at most h + 2a/√3 = 40 − √3 r. The last solution is at r = 4 mm, at the opposite end of the turn. At r = 7.96 mm the entire ellipse misses that plane by at least 6.858921 mm. Decreasing the step of the radius continuation cannot reach the requested section there.

The first true transition has centre (−26.212876, 7.96, 26.178235) in mm. Its two contacts are (−26.212876, 0, 26.178235) and (−33.106438, 11.94, 26.178235). The latter follows by adding r times the common outward normal (−√3/2, 1/2, 0). The transition has moved √3 r/2 = 6.893562 mm along the straight Edge from the old split. Interchanging x with −z gives the opposite transition and reflecting in z gives the lower turn.

In an isolated measurement, rotate the cylinder to the axis of the [inclined cylinder fixture](../kernel/crates/geometry/src/test_support/blend_fixtures.rs), reversing the axis as necessary. Use sin α = √(2/5), cylinder parameters π ± asin √(3/8) and the centre ellipse as the guide. Fit the selected Edge separately. March between the two transitions from each end using the plane through the destination centre with the tangent of the straight run as normal. At each radius and in both directions the offset marcher reached the destination plane in 16 steps. The first column of errors includes both contacts and the centre at all accepted stations. The second measures the delivered Surface against the two exact contacts at 33 equally spaced parameters. The third measures chord distance between the recovered and original centre after inverting nine points of the delivered Surface from spring to spring at each parameter. Errors in mm are rounded up.

| Radius in mm | March | Fitted springs | Inversion | Intervals per join |
|---:|---:|---:|---:|---:|
| 3.98 | 5.54 × 10⁻¹⁰ | 4.19 × 10⁻⁷ | 7.28 × 10⁻⁹ | 512 |
| 4 | 4.46 × 10⁻¹⁰ | 4.19 × 10⁻⁷ | 7.24 × 10⁻⁹ | 512 |
| 4.02 | 3.49 × 10⁻¹⁰ | 4.20 × 10⁻⁷ | 7.21 × 10⁻⁹ | 512 |
| 7.96 | 1.31 × 10⁻⁸ | 2.47 × 10⁻⁷ | 8.97 × 10⁻⁹ | 615 |

For each turn join a straight band on the two tangent planes at each end. Use 8 mm of straight travel and the incident fit span on the turn to set the [contact lever](fillet-curvature.md#tangency-across-the-shared-section). Check the position and tangent planes on the full shared section from spring to spring. With the direct normal difference alone the first three rows each took the full budget of 4096 intervals on each of the two angular spans. The last row needed 30158 intervals apiece in a diagnostic run allowing the proof to finish. The table gives the counts with the combined bounds. The budget and acceptance criteria are unchanged.

The [regression test](../kernel/crates/geometric-algorithms/src/blend_build/guide_tests.rs) now compares the analytic guide in both directions and the independent march between the two prescribed sections at all four radii and at 7.99 mm. It inverts five positions at each of 33 stations on each fit, giving 2475 inversions. Each join must pass the tangent-plane check over the entire section.

### Carrying the four shifted contacts

The [tracer](../kernel/crates/operations/src/blend/trace/terminal.rs) keeps the ordered guide where it can carry the whole run. Replacing it whenever a pair of neighbouring contacts could bound a band removed existing splits and lost 14 matches, including references in subsequent Sketch and Hollow features. Where a numerical rejection prevents a constant circular chain from reaching its limits, the tracer collects the transitions on the neighbouring bands before trimming any of them. The contact must leave its Face in the direction of the joint, reach the next Face across a smooth Edge and carry both contacts onto the two new supports. An ambiguous transition cannot prescribe the next section. Opposite traversals exchange the contacts. Both limits are required to replace the coordinate. The trims on each neighbour must retain a positive interval. Each chain can change coordinate once. The original rejection survives an unsuccessful continuation.

The [march](../kernel/crates/geometric-algorithms/src/blend_build/guide.rs) starts with the smaller of the lengths for the target turn at the ball curvature and at the larger of the two angular speeds of the contact normals. Both speeds follow from the support derivatives and the solved rates per unit of centre travel. At 7.99 mm the cylinder offset has radius 0.01 mm. Using only the ball radius could exhaust the step reductions at the first station.

On that turn positional refinement alone left a tangent error on the planar spring. In the first fitted interval the normal difference reached 0.00007451 at a lever of 0.044737 mm, exceeding its share of the tolerance. The [fit](../kernel/crates/geometric-algorithms/src/blend_build/chunks.rs) now includes the distance of each exact radius vector from the fitted normal line in the residual of regular independent rolls. The same [contact check](fillet-curvature.md#contacts-between-stations) verifies position and tangent planes on both springs over **every** fitted interval. The test uses the first-order budget for a circular Fillet.

| Radius in mm | Fitted intervals | Checks on cylinder | Checks on plane |
|---:|---:|---:|---:|
| 3.98 | 56 | 306 | 288 |
| 4 | 56 | 305 | 291 |
| 4.02 | 56 | 320 | 306 |
| 7.96 | 74 | 319 | 703 |
| 7.99 | 90 | 335 | 1229 |

The [pivot sweep](../kernel/crates/testing/tests/sweeps.rs) checks the change at 4 mm, the contraction of the centre path at 8 mm and rejection at 8.01 mm. At 7.96 mm the four centres agree with the two analytic turns within the linear resolution. The [assembled solid](../kernel/parts/fillet/pivot-with-two-turns-between-shifted-straight-runs.test.toml) has twelve Faces. Its volume of 137133.81422148 mm³ agrees with the earlier solid at 137133.81422273 mm³. Its area differs by less than 0.00000006 mm².

### Orientation at shifted contacts

The [independent guide](../kernel/crates/geometric-algorithms/src/blend_build/guide.rs) now uses the order of the contacts at both prescribed limits. With the direction T of increasing travel and the radial direction e, the contact from left to right turns towards e × T. Thus T points along right × left for the two radial unit vectors. Use the signed support normals for the two vectors. A pair parallel within the angular resolution at the ball radius gives no resolved orientation. The same offset derivatives supply the signed tangent and the rates for the march.

On a regular independent roll, the [section frame](../kernel/crates/geometric-algorithms/src/blend_build/section.rs) also follows the contacts. Project the vector from the centre to the middle of the chord into the plane of the section and normalize it. The vector is the bisector of the minor arc. Differentiate it with the same linear combination of velocities before projecting and normalizing. This removes the rotation induced by pairing the contact with an unrelated point of the Edge. The Edge still fixes the angular origin on ordered runs and at tangent run-outs.

At a joint the affine map from the first angular coordinate to the second has slope +1 or −1 according to traversal. Its intercept is the signed rotation from the second radial axis at zero to the first, around the oriented axis of the second section. The [tracer](../kernel/crates/operations/src/blend/trace/rim.rs) applies this map to the shared PCurve and to a fold apex. Profile scales on noncircular sections are unchanged. Computing only the slope failed both the closed eight-piece ring and the round of a Subdivision crease with a run-out at each end. Both build with the full map.

The [cylinder test](../kernel/crates/geometric-algorithms/src/blend_build/guide_tests.rs) carries each of six successive 30° arcs on the same nominal 180° Edge. At one end the nominal and actual tangent can differ by 150°. Orienting the march alone still left normal errors times the radius up to 1.65 × 10⁻⁵ mm at the sampled stations. All six now meet the 10⁻⁵ mm allowance in position and angle times radius, and recover the same section at 990 points by inversion. The pocket exhibits an actual reversal at a change of support. Each terminal reuses one offset evaluation. Each joint needs at most two section frames and one angle. The change adds no persistent storage.

### Where a contact changes support or ends

The [guide](../kernel/crates/operations/src/blend/definition.rs) uses the tangent of the Edge Curve at a Vertex. Propagation applies its angular limit to the guide and to the openings between the incident supports. Joining the bands requires the guide directions to agree over the lever of the section and the supports to agree where a contact actually changes Face. A fitted Surface can have a different normal error at the Vertex and at the crossing. Evaluate the opening at the estimated crossing when forming chains and again at the measured crossing when tracing them. In both tests the opening times the radius must fit within the tolerance of a shared section. The [tracer](../kernel/crates/operations/src/blend/trace.rs) uses the same measurement to decide whether the ball rolls along the Edge or crosses it onto the adjoining Face. When the contact lies beyond the Edge for the entire run, there is no crossing to measure and smoothness must hold along the Edge.

An existing cap or mitre bounds the band where it meets it. At a crease that the ball cannot cross, a rim from the Vertex to one contact can close the end while the opposite contact is still inside its support. A contact leaving that support farther along the extension cannot move this limit. A wall lying flush with an end can grow over it. Where an existing Edge bounds a rim, the Vertex and both contacts determine the plane. With both contacts free, the natural section of the roll can close the end only if it contains the Vertex. Intersections with the supports and the band bound the end Face.

At the end of one selected Edge the ball can reach two rims at different stations. This occurs on a twisted Sweep even with a tangent path because its curvature changes at the joint. The end treatment depends on which contacts reach the boundary.

| Contacts at the end | Limit of the Fillet |
| --- | --- |
| A rim at the terminal station and a contact inside the opposite support | Use the section through the Vertex and the two contacts at that station. |
| Two exits on Edges through the Vertex, with both rim segments in the same plane | Intersect that plane with the band between the two measured exits. Keep the parameter of each contact separately. The interior of the cut may extend past either exit. |
| Another selected round continues across the crease | The two rounds require a common mitre or a transition bounded by mitres. A separate planar end would overlap the other round. |
| No valid closure at a crease | Report the Vertex where the band remains open. |

The two-exit case uses the outermost crossing on each extended contact in the direction of the end. Each must be an exit in a Point, and the cut must leave positive length on both sides without intersecting the opposite cap. Selecting the exits takes one pass over the contact events. A plane intersection supplies one cap segment shared by the end Face and the band. Its samples bound the search for cuts on the band just as for caps against existing Faces.

The cap search treats the ends of the sheet as a group. An unbounded extension needs the neighbouring Faces to grow and intersect the sheet, so it can invalidate the caps of the other ends. An unpaired crease without a wall or a free rim has a different contract. It must close in a verified plane before the Loops are built. Record that end when collecting the walls, retain the caps and mitres for the other ends, then check the plane against the resulting contacts. A missing or ambiguous closure still refuses the entire Fillet. The temporary set holds one piece index and end index per pending section. It stays empty for chains bounded entirely by existing walls.

The initial search for cuts with a nearby Face extends a little beyond its boundary. Before growing the search farther, apply the same interior test used for a cut. A tangential branch with its middle on the rim of the band or outside it cannot supply a cut to extend. A transverse branch can enter the band farther along. This check costs one Curve evaluation, one PCurve evaluation and a location on the band per tangential branch reaching the search boundary.

At a cap Point each incident Curve contributes the distance from its end to the Point plus its own tolerance. The Vertex takes the largest of the two radii and the Point's tolerance. A displacement of a contact end can be larger than that of the cap Curve while the cap Curve has the larger tolerance. Combining these maxima independently would charge the displacement twice when the cap already encloses that contact.

The joints within a cap and the end of a mitre follow the same rule. The tolerance of a cap Curve is its distance from the Surfaces it lies on. Where its end lies beside the corner, that distance belongs to the corner alone. The contact of a round of 6 mm that crosses a hollow crease 9.4 × 10⁻⁵ mm off the neighbouring round meets that round only 4.1 × 10⁻⁴ mm beyond the crossing. A corner on the crease holds the end of the mitre there with 4.8 × 10⁻⁴ mm. Charging both distances to the mitre and again to the corner asks for 1.02 × 10⁻³ mm, more than a Vertex may have.

From such a corner the neighbouring round goes on along the crease to its own contact. That stretch is an Edge only while it is longer than ten times the tolerance of the corner (`MIN_FEATURE_FACTOR`). It is about the radius times the slant of the crease times the sine of the angle between both rounds, and the end of the mitre lies half the slant times this length beyond the crossing. On a crease that leans by a fifth or more a corner that holds the end of the mitre therefore leaves too short an Edge, whatever the radius.

A contact crosses the crease at a large angle. The crossing is therefore known as well as the contact, although the place where the contact pierces the other round can be known a thousand times worse. The two crossings of both rounds tell how many corners stand on the crease:

| The two crossings on the crease | Corners |
|---|---|
| Within the largest local tolerance of each other | One for both. It lies on the crossing where the two are not told apart, otherwise in the middle between them, where it needs the least tolerance |
| Farther apart, and the Edge between them is longer than ten times the tolerance the first corner needs | One on each. The larger round goes on from the first along the crease to the second |
| Farther apart, and too near for that Edge by the tolerance of the crease | One for both, in the middle |

Where no corner within the largest local tolerance holds the crossings one way, the other way is taken. Where neither holds them, there is no corner on the crease, and the sewing ends both rounds where they meet.

One corner for near crossings is right because of what it leaves to the next operation. Between two corners stands an Edge as long as their distance d, and a later operation may widen them to a tenth of d before that Edge is too short. One corner in the middle takes d / 2 and what the crossings are known to, and leaves the rest of the largest local tolerance. For crossings 3 × 10⁻⁴ mm apart that is 3 × 10⁻⁵ mm against 8.4 × 10⁻⁴ mm. A round that grows also changes its topology only once this way.

A crease that bends parts the crossings as one that leans does. Where a bar is bent along a circle and its end is rounded, the long Edge that two side Faces share leaves the end at a right angle. The round beside the flat side crosses it at the depth r, the one beside the curved side, whose radius is R, r² / (R − r) deeper at the outer side of the bend and r² / (R + r) less deep at the inner one. So the same bar gets one corner on each long Edge at a small radius and two at a larger one: at R = 51 mm one up to r = 0.2 mm (7.9 × 10⁻⁴ mm apart) and two from r = 0.25 mm on (1.2 × 10⁻³ mm). The rule asks only how far apart the crossings are, not what parts them. The [tests](../kernel/crates/operations/src/blend_tests.rs) hold the corners and the volumes of bars bent by 5 to 1000 mm against the closed form, and the ends of a bar along a spline in space are rounded with the same radii.

The middle matters most on a crease between two fitted Faces. Two rounds of 1 mm cross one that is known to 1.55 × 10⁻⁴ mm at places 8.7 × 10⁻⁴ mm apart. A corner on either crossing would need 8.8 × 10⁻⁴ mm to hold the other. The one between them needs 4.5 × 10⁻⁴ mm, and it lies within 10⁻⁷ mm of both rounds.

The tolerance of the crease is no part of these ways. A corner is the larger of what it needs for the crease and of what it needs for the ends of the two contacts, each of them its distance and what the contact is known to. The same holds along the stretch between two corners: a corner holds the end of the stretch by its distance and the tolerance of the stretch, and its own tolerance beside that, not on top of it. Two rounds of 1.8 mm that cross a crease known to 1.9 × 10⁻⁴ mm at places 1.76 × 10⁻³ mm apart are too near for an Edge of that tolerance. The corner between them needs 8.9 × 10⁻⁴ mm. With the tolerance of the crease on top of the way it would need 1.07 × 10⁻³ mm, more than a Vertex may have, and both rounds together would be refused.

| The corner on the crease | The mitre |
|---|---|
| Holds the end of the cut and leaves the stretch long enough | The cut of both rounds, its end held by the corner |
| Cannot hold how well that end is known | The plane section through the corner and the centre of the ball, which ends in the corner |
| Knows that end but cannot hold its distance | No corner there. The next row of the table above decides |

| Boundary in the end plane | Construction |
|---|---|
| The entire prescribed Curve lies in the plane | Keep it with its PCurve. This includes a chamfer chord and a circular section whose centre lies in the plane. |
| The section departs from the plane | Intersect the band with the plane between the contacts. Both Faces use that Curve. Fail if the intersection cannot connect the contacts. |

The [part tests](../kernel/crates/testing/tests/parts.rs) knit each annular fill to its neighbouring sheet and repeat the operations on the same solid after a STEP round trip. They select only the straight rim Edge for a 1 mm fillet and an equal 1 mm chamfer. Each result must be a valid solid with the requested section reaching both terminal Vertices of the tangent chain.

### Where two runs meet

The [mitre](../kernel/crates/operations/src/blend/cap.rs) belongs to the two pieces carrying its contacts. A change of support subdivides a run without moving its end. The Vertex identifies the pair of runs and their outward directions. Their supports must account for every incident Face because any intervening Face needs its own cut. Follow both runs through their subdivisions to the meeting, using the same limit between successive crossings as for an undivided extension. Use the actual pair of supports there to walk the opposite rim.

The incoming piece records the crossing even at a subdivision. To remove the joint there must be a distinct interval of both contacts between the meeting and the joint, measured by the same minimum Edge size as for a split in the band. At a shared station both pieces carry boundary information. Keep the joint for the intersection of the sheets.

| Contact geometry | Limits of the mitre |
|---|---|
| A common support | The two contact Curves meet on that Face. The intersection of the bands goes from the meeting to the opposite rim. |
| Separate supports | The two creases between the supports bound the intersection. Where a roll intervenes between successive crossings, apply the same rule to the two resulting pairs. |

With separate supports, compare the two pairs of crossings on their respective Edges.

| Crossings on the creases | Common cut |
| --- | --- |
| Both pairs coincide within their summed tolerances | Trace the intersection of the bands between the two shared Points. |
| The pairs differ and exactly one band crosses both creases at one station | Test that band's cross section on the other band. Use the section's ends on the crease Edges and retain each contact's measured station. |
| Neither band supplies a unique section | The rounds need an intervening roll or another transition. |

The section needs a PCurve on the opposite Surface. Its fit and measured deviation over the full range must fit the local tolerance budget, as must each contact separation plus the two crossing tolerances. The larger bound governs the shared Curve. Each band traverses it according to its own Edge order. Reversing the selection preserves the construction because the crossing stations identify which band supplies the section. The additional work consists of one projection and deviation check for the section and the usual cap samples on both bands.

A crease can be locally smooth for the ball where one contact reaches it. The support walk checks whether that crossing is an exit of a section before changing Face. Both contacts must cross their incident rims once in the direction out of the piece, each in the interior of a Lane. A single round keeps those exits for the end plane. For two selected rounds the pair must supply a section or meet on both creases. Two staggered bands still need the support walk. This decision removes only the matching plain changes. The crossing data stay available for the cut and all cap checks. Testing a candidate costs a pass over the contact events plus, for a paired end, a scan for its partner and the crossings of the two bands on the creases.

A unique meeting and the whole cut have to fit on the participating pieces. An unresolved crossing or a cut spanning a change of support cannot close a piece by itself. Only after every cap passes validation can the [tracer](../kernel/crates/operations/src/blend/trace.rs) discard the parts beyond a mitre. Otherwise the complete extensions remain available for the sheet intersection.

### A mitre that begins beyond the Vertex

Where the outline of the common Face turns back at the Vertex (the tip of a notch, the neck between two columns that run into each other), both contact Curves go on past the Vertex inside that Face and cross there. The result is what the two runs take together, so the mitre begins at that crossing however far away it lies, and an end Face at the Vertex would leave material that the other run takes.

For straight Edges whose outline opens by φ and strips of the widths a and b, the crossing lies (b + a · cos φ) / sin φ beyond the Vertex on the Edge of a, for equal widths a / tan(φ / 2): one width at a square notch, 2 at 53°, 5.7 at 20°. On Edges that bend towards the inside of the Face it lies farther. The contact circles on the top of two columns of the radius 10, whose axes stand 16 apart, cross 1.5 widths beyond the corners for a round of 1, measured along them, 2.1 widths for one of 1.9, and at a round of 2 they only touch, 2.6 widths beyond: the neck between the corners closes.

No tangent plane at the Vertex tells this place on a bent Edge, so the [search](../kernel/crates/operations/src/blend/trace/mitre_reach.rs) follows both contact Curves. The sheets are built first, as at any end, and their own contact Curves are intersected: that finds the crossing where it lies on both, for the intersection of two Curves. Only where it does not, the contact Curves are followed beyond the sheets, over twice the length each time, at most to the farthest corner of the supports. A sheet that ends less than a quarter of a width past the crossing is then built again, as far as the table says: the intersection of both sheets has to be followed through that place, and the crease runs from it back towards the Vertex. So the usual corners, whose outline turns by up to 120°, keep the sheets they have.

| The contact Curves on the common Face | The sheets reach | The end |
|---|---|---|
| Cross before the Vertex on both Edges, or the runs continue each other there | As at an end of a run on its own | The cap search, else an end Face |
| Cross beyond the Vertex | As at an end of a run on its own where that holds the crossing with a quarter of a width beyond it, otherwise one width of the wider strip past it | The mitre from the crossing, also where the contact Curves have left the Face before it and the bands cut each other only below its far rim |
| Run past each other as far as the Face goes: the strips take the whole neck between them | As at an end of a run on its own | A run of one Edge closes around as a ring where the rest of the rim of its support lies in its strip or carries the other run. Otherwise `NoCap` at the Vertex |
| Cannot be followed as far as they would cross: a blend has no cross section any more | As far as the blend goes | `NoCap` or `CannotExtend` at the Vertex |

The third row builds the rounds of two columns whose neck has closed: two rings that cut each other in one crease from corner to corner. It refuses a ring beside two straight runs (a column at the side of a block, once the contact circle no longer reaches the contact line of the side) and runs of several Edges whose first and last band meet across the neck: there bands of runs that share no Vertex would have to meet behind the ring.

Three closed forms check the volume in the [tests](../kernel/crates/operations/src/blend_tests.rs). With A(d) the area of the top whose rim has moved inwards by d, a round of radius r along the whole rim takes the integral of (A(0) − A(r − r · sin t)) · r · sin t over a quarter turn, a chamfer that of A(0) − A(d). A(d) is the union of two discs for the columns, the plate less a wider notch for a notch, and the block with a smaller disc before it for the column at its side.

## Closing a round at a tangent end

When the supports become tangent at an Edge end, the section solve loses rank. [An Edge that ends where its Faces are tangent](fillet-radius.md#an-edge-that-ends-where-its-faces-are-tangent) tells where the sides of both contacts are asked before such an end, and how the round is built beyond that place.

A contact there past the Edge by more than its tolerance requires a search for a crossing. From a fully open sample, bisect the smaller of the two signed contact clearances. The section lies on both supports only while that lower bound stays positive. The limiting contact can change during the search. In particular, one can leave its support and come back before the other leaves. Advance the open end of the bracket only when both distances are positive. Each sampled exit then limits the search to the interval before that exit. The final section must have one contact on the Edge within tolerance and neither beyond it. This costs one bisection and constant storage for both contacts. An excursion between samples can escape detection.

## A contact along a split rim

A round can consume a wall exactly when its radius reaches the height of the wall. The contact then follows the opposite rim. Earlier operations may have divided that rim among several Edges. The [boundary crossing](../kernel/crates/face-algorithms/src/lib.rs) supplies the Lane spans in contact order. A point incidence at a Vertex contributes no interval.

| Contact on a support | Boundary of the blend |
|---|---|
| One Lane interval | Use its Edge with the verified affine parameter map to the contact Curve |
| Consecutive Lane intervals | Split the contact at each common Vertex and apply the one-Lane rule separately to each span |
| An Edge also selected for rounding | Leave the segment off the support for the intersection of the two rounds |
| Gap, overlap, distinct Vertices or missing map | Refuse that boundary |

Each split must lie strictly inside the retained contact. The two measured parameters agree at parameter resolution, the Lane ends identify the same Vertex and the contact reaches it within the sum of tolerances. The Vertex encloses both its original tolerance and the contact with its deviation. The [sheet builder](../kernel/crates/operations/src/blend/trace.rs) walks the spans once with constant auxiliary storage. Each additional Edge contributes one segment and one parameter map to check.

## Locating the end section through a Vertex

The section plane is perpendicular to the motion of the ball. A curved guide can carry both contacts beyond the Edge end while the plane there misses the Vertex. The [section search](../kernel/crates/operations/src/blend/trace.rs) measures the signed distance from the Vertex to the section plane, positive in the direction of motion into the Edge. The following limits apply.

| End condition | Search |
|---|---|
| A rim fixes a contact | Keep the station prescribed by the rim |
| A contact runs out | Keep the end within the minimum feature length. Otherwise search toward the interior only |
| Both contacts are free at an isolated end | Keep the end within the plane tolerance. Search inward for positive distance or on the traced extension for negative distance |
| An end where several bands need a common closure | Do not move an end independently |

The plane tolerance sums the Vertex tolerance and the larger contact tolerance. The search doubles its physical reach from the minimum feature length, stopping within half the Edge parameter range and within the available trace. A sign change brackets the station for bisection. The two free contacts must stay inside their respective Faces without crossing a boundary up to that station, and the plane through the centre and the two contacts must contain the Vertex within tolerance. The retained strip ends at that same station.

Each step costs one fitted circle evaluation. Finding and refining the bracket takes logarithmic time in the ratio of the search span to the resolved span and constant additional space. The end check scans the cached contact crossings and incident ends.

### Two bands on the same pair of supports

Two free ends at the same Vertex can be consecutive pieces of one roll when the guide splits there. Once the cap search has found no wall and a section must move, the builder looks for exactly one other open end there. It rejects a further incident section. Both bands must have the same convexity and the same two supports in travel order. Their outward section normals must oppose within the angular tolerance over the larger width. Each pair of contacts must coincide within the sum of its tolerances.

When both sections pass these checks, the builder closes them together at their respective stations. The bands share one Curve with a Lane on each Surface. The ordinary joint checks still apply to that Curve. Mismatched sections leave the original cap failure in place. The second section uses the same bounded search and requires no additional search over pairs of bands.

## A mitre ending on the common rim

When the two bands meet at the rim of both supports, each contact walk locates its own end. When both walks end on one Edge, the [mitre construction](../kernel/crates/operations/src/blend/cap.rs) gives the two uses of the shared Curve one common centre and parameter there: the Edge crossing where the two results are not told apart, otherwise the middle between them. Its tolerance must contain the crossing and the two walk results, each with its own uncertainty. The join to the shared Curve then measures the displacement from that same centre on both sides. A difference between walks enters the bound only once.

This requires two distance evaluations and constant storage per such corner. A Vertex, a continuation beyond the rim or a cap walking over another Face keeps its own location. The usual local tolerance limit applies to every resulting corner.

## A shared section between independent rolls

A change of guide Edge can separate two fits even when the supports are identical on both sides of the section. The [roll trace](../kernel/crates/operations/src/blend/trace.rs) treats this like a change of support or of rolling constraint. Measure the shared Curve on the second blend, bound its deviation over the full interval and enclose both ends of the Lane and both contact ends in the corner tolerances. An unverified interval or a required tolerance above the local limit prevents the join.

The proof travels with the Lane to the sheet check. The cost is one adaptive interval verification per shared section and constant work at the corners. A split of the same roll on the same supports with unchanged constraints keeps its original tolerance.

## Where a contact passes over a seam

Two rolls through a Vertex can share a section if their supports meet smoothly where the contacts pass. A seam can be tangent at the Vertex and open farther away. The [chain search](../kernel/crates/operations/src/blend/definition.rs) uses the positions of both contacts from one ball solve at the Vertex. In a right angle each contact lies a radius from the Edge on its support, while the arc from the shoulder to that contact on the ball measures only π/4 times the radius.

Let **a** be the unit tangent of the chain and **b** the unit tangent of the seam pointing away from the Vertex. Removing the component of **b** along **a** gives **q**. For a contact displacement **d** from the seam endpoint, the estimated travel along the seam is (**d** · **q**) / (**q** · **q**). This is the closest approach to the line through the contact parallel to **a**.

| Projected displacement | Section choice |
|---|---|
| Behind the Vertex or unresolved within the two Edge tolerances | The seam gives no separate crossing |
| Ahead and the opening times the radius fits the local tolerance limit | The seam permits a joint |
| Ahead and the opening times the radius exceeds the limit | Separate the rolls and seek a mitre |

The estimate uses the speed at the Vertex and stops at the opposite end of the Edge. It costs one Curve evaluation at the seam endpoint and constant storage per seam. The completed shared Curve still requires verification over both Lanes.

### A joint beside the seam

The section that two rolls share goes through their Vertex. A contact can pass the seam a little before or behind it: the seam leans along the chain, or the two supports open with the distance from the Vertex. Between the seam and that section the roll stands on the support of its neighbour. This part is a band of its own only if its contact can be an Edge of the Body, which has to be longer than ten times the tolerance of either Vertex at its ends. The corner on the seam holds the contacts of both rolls there, about the opening times the radius apart, and the seam itself. The corner at the other end belongs to that end and is not asked.

| Contact of the part between the seam and the section through the Vertex | Shared section |
|---|---|
| Certainly shorter than ten times the tolerance of the corner on the seam | At the seam: the contact of the one roll lies as far beyond it as that of the other lies before it, and the neighbour begins there |
| Longer, or not told apart from that | Through the Vertex, and the part is a band of its own |

The rule holds for the round of a ball and for a chamfer with two equal offsets, whose contacts are those of a ball. The contacts of any other chamfer are measured from the Edge of each piece and lie apart at the seam however little it opens.

The [joint](../kernel/crates/operations/src/blend/trace.rs) asks only for changes of support beside an end. It solves up to three sections of the neighbour through a given contact and projects one Point onto the seam.

## A free section at the end of the Surface data

The last available section of a roll can coincide with the guide endpoint. The [end search](../kernel/crates/operations/src/blend/trace.rs) admits that section when the data ends there and both contacts can move freely. A support change or a return of the guide still needs the ordinary cap search.

| Vertex relative to the terminal section | Construction |
|---|---|
| In the section within tolerance | Keep the contacts at the end |
| Towards the retained roll | Locate the natural section through the Vertex inside the trace |
| Beyond the available roll | Move the contacts inward by the missed plane distance at the terminal speed and cut through both contacts and the Vertex |

The side of the Vertex is measured along the motion of the section, the normal of its plane that points forward along the Edge. The frame of a section does not give that normal by one formula: a circle has its first axis at the shoulder and its second at the right contact, a chord and a conic have the first from the left contact to the right and the second at the shoulder. The turn from the first axis to the second is therefore opposite, and the [section](../kernel/crates/geometry/src/blend_surface.rs) itself gives the direction.

The last construction reflects the first-order estimate of the missing station into the available interval. The displacement must fit inside the retained trace and the nearer half of the Edge. It provides room for the planar cut to curve back towards the terminal station between the contacts. Both contact paths must stay inside their supports without crossing a rim. The cut must connect the two contacts on the original band, and the two rims from the Vertex must lie on their respective supports. The measured Curve and Lane tolerances apply throughout.

Each candidate stores the two original trace parameters, 16 bytes. An oblique section adds one intersection of the band with a plane. The rims use the same two support intersections as a natural free section.

## Width where the contacts meet

The [strip width](../kernel/crates/operations/src/blend/trace.rs) at a regular end is the greater of the two distances from the guide to the contacts. Both Points come from one section solve. At an end classified as a tangent runout the two contacts meet the Vertex, giving zero terminal width even when the section equations there are singular. This applies only to the original endpoint. If trimming or an earlier stop has moved the end, measure the section at the retained station.

The endpoint widths determine the space needed by neighbouring rolls. The strip also needs a width for its own search window. If neither endpoint gives a width above the Edge tolerance, use the section halfway along the retained parameter range for the window. This costs one additional section solve for such a strip and no additional storage per Edge. All contact fits and the final Lane checks still cover the retained intervals.

## A tangent contact returning to the guide

A contact can enter a Face at a tangent runout, stay inside and still touch the Edge being rounded over a short interval. Splitting there would leave the two sides of the strip indistinguishable. Read the ordered crossings from the tangent end, reversing entry and exit when reading from the upper end.

A contact can also pass the guide beside such an end. In a blend that [closes there itself](fillet-radius.md#sections-beside-the-tangent-end) the place of the ball across the guide is modelled. An error of that place slides both contacts along two Faces that are almost one, and one of them can lie outside the guide up to the Vertex, by more than the tolerances of contact and guide. It lies on the Face beyond the guide all the while, so it has left neither support, and the strip runs on.

| Evidence | Treatment |
|---|---|
| A hit at the terminal Point itself | Keep the hit with the end. |
| Immediately after entry at the original tangent endpoint, a touching interval lies entirely on Lanes of the guide, its midpoint classifies inside, and the strip still fits in one Vertex at the far end of the interval | Keep that hit with the end too. Both hits remain available for the boundary walk. |
| Next to the terminal hit at the original tangent endpoint of a blend that closes there itself, the contact passes out over Lanes of the guide towards that end, and halfway from the hit to the end it lies on the other support within its own tolerance | Keep that hit with the end too. |
| A later hit, a different Edge, a resolved strip, or any other classification | Use the ordinary support transition rules. |

The bound on strip width is the sum of the two contact distances to the guide at the same station. It uses the same Edge tolerance, minimum size and local tolerance limit as a terminal section. Checking the immediate neighbour needs at most one extra section sample and one Face classification, or one projection onto the other support, per end and side, with constant extra storage.

## A cliff at a shared section

The two rolls at a joint must admit the same cross Curve within local tolerance. A roll constrained to run along a sharp Edge can place its contact too far from the section of its neighbour even when neither contact crosses a support boundary.

| Result of the section check | Action |
|---|---|
| The shared section fits | Keep the rolls. |
| A contact overflows a support | Report the crossing with the guide and the crossed Edge. |
| The section exceeds tolerance, neither contact overflows, the guide changes over the same two supports, and exactly one of the four contacts rolls along a cliff chosen automatically | If notching is allowed, trace again with that Edge excluded from rolling. |
| An explicit cliff, no eligible contact, multiple constrained contacts or a failed retry | Preserve the first failure. |

Identifying a single constrained contact takes constant time and one optional Edge ID per builder. Each retry adds one distinct Edge to the exclusion list and costs another trace of the chains. The new trace must satisfy the same section and sewing checks.

## A cliff beside a notch

Where a support is narrower than the reach of the ball, the ball never stands on it. What becomes of its far Edge is asked in this order:

| The far Edge of the support | The blend |
|---|---|
| Meets a Vertex at which the chain ends: the Face behind that Edge closes the blend there. | Is carried on along both supports and cut off by that Face all along, as at any [end](blend-end-faces.md#what-ends-a-band). Where the Edge runs from the one end of the chain to the other, the two cuts are one. The ball rolls along the Edge only if the caller names it. |
| Lies in the middle of the chain. | The ball rolls along the Edge where the blend can be built with it, and the blend notches over it otherwise. |

The end comes first so that the result goes on smoothly with the size. A flat milled into a shaft of radius 13 ends at a wall 2.5 mm high, and the arc over that wall runs from the one end of its foot to the other. The shaft cuts a round of that foot off at both ends up to the size of 2.5 mm, and all along from there on: the round adds 18.142 mm³ at 2.4999 mm and 18.145 mm³ at 2.5001 mm. A ball that rolled along the arc from 2.5 mm on would add about 15.4 mm³ there. A [unit test](../kernel/crates/operations/src/blend_tests.rs) holds the volumes at 2.4, 2.6 and 7 mm against the integral over the height of the wall.

In the middle of a chain the choice is not made for each blended Edge alone. Two blends that meet at a corner of that support could then end differently: the ball on the far Edge has its centre nearer to the support than the one that notches, so the two bands meet in a step, although both have the same radius. Blends of one convexity that meet at a Vertex over one support, and all lie beyond it, therefore keep its far Edges together or notch over it together.

| The blend beside a kept far Edge, over the same support | The kept Edge |
|---|---|
| Keeps its own far Edge | Stays |
| Stands on the support somewhere along its blended Edge | Stays: the support gives the centre of its ball |
| Lies beyond the whole support and notches: its far Edge is smooth, is blended itself, or no ball rolls along it | Is given up, and the chains are traced again with a notch there |

A given-up Edge makes a notch of its blend, so the rule goes on at the other end of that blend: a closed ring of rims notches as a whole as soon as one of them has to. Blends without a common Vertex stay independent of each other. Edges of the opposite convexity, Edges named by the caller and all Edges under the option that keeps them stay in any case.

The case that shows it is a hexagonal ring with a wall 5.13 thick whose inner rims carry rounds of 10 ([library part 00537991](../kernel/parts/fillet/library-part-00537991-whose-rounds-mitre-through-a-wall-thinner-than-their-radius.test.toml)). One outer rim has an older round, so the top of that wall ends in a smooth Edge. Each blend for itself, four rims kept the outer Edge and two notched, and of the two neighbours of the older round, which are mirror images of each other, only one kept its Edge. All six notch now, as in the reference.

The plain form is a square bore in walls 5 thick, one outer rim of which carries an older round of 2. Each of these parts has the volume of its closed form:

| The rounds of the four rims | Their centres |
|---|---|
| [4.99](../kernel/parts/bugs/rounds-4-99-of-a-bore-in-walls-5-thick-one-with-a-round-outside.test.toml) | 4.99 below the top: three stand on it, the one beside the older round notches, and both give the same centre |
| [5.01](../kernel/parts/bugs/rounds-5-01-of-a-bore-in-walls-5-thick-one-with-a-round-outside.test.toml) and [5.1](../kernel/parts/bugs/rounds-5-1-of-a-bore-in-walls-5-thick-one-with-a-round-outside.test.toml) | 5.01 and 5.1 below the top: all four notch, although three could keep their outer rims |
| [5.01 without the older round](../kernel/parts/bugs/rounds-5-01-of-a-bore-in-walls-5-thick.test.toml) | 5.00999 below the top: all four roll along the outer rims |

The check runs once per trace after the changes of support. Without a kept Edge it reads each piece once; otherwise it costs the crossings of the contact Curves beside a kept Edge with their support, and one more trace where it gives up Edges.

## A ridge inside a closed band

The contacts of a rolling ball may both advance while the arc between them turns back. The boundary of the swept volume then omits a region strictly inside the band. The two sides of this region map to the same Edge between two cusps. One more Loop on the Face uses that Edge twice in opposite directions, each Lane with its own PCurve. Both contact Loops and the genus of the Body stay unchanged.

| Shape of the band | Treatment |
| --- | --- |
| The whole section advances at every fit knot | Keep the band. |
| A folded analytic band has a known apex | Use the axis trim and its checks at the adjoining bands ([Blends around an arc that bends more tightly than they are wide](blend-folds.md)). |
| A constant circular section on a ring has one interior fold | Solve for a common ridge and verify both sides before inserting the Loop. |
| A fold reaches a contact, crosses the seam, needs multiple ridges or cannot be resolved | Reject the section. |
| The ring is subsequently opened by another cut | Reject the folded piece until the new trim can be intersected with the ridge. |

### Two stations of the same ball path

Let C be the path of the centre and r the radius. A Point X on the ridge is at distance r from C at two stations a = m − h and b = m + h. At both stations X − C is perpendicular to C′. Equations written directly for the two stations become identical at a cusp. Instead set

- D = (C(b) − C(a)) / (2h)
- A = (C′(b) − C′(a)) / (2h)
- J = ((C′(a) + C′(b)) / 2 − D) / h²
- q = X − (C(a) + C(b)) / 2

The two balls meet in a circle perpendicular to D, with radius √(r² − h²|D|²). Measure the angle θ of q on the circle from the projection of A into its plane. Adding and subtracting the two tangency equations, cancelling powers of h, leaves

- q · A = D · (C′(a) + C′(b)) / 2
- q · J = D · A

At h = 0 the three differences become C′, C″ and C‴ / 3. To preserve accuracy near zero, integrate C′ / 2, C″ / 2 and (1 − t²) C‴ / 4 at m + ht over −1 ≤ t ≤ 1. Splitting at the fit knots and using three Gauss points on each span integrates the quartics of a quintic fit exactly up to roundoff.

Choose the knot of maximum curvature κ in the single interval with rκ > 1. Its speed defines a parameter scale s = r / |C′|. Follow rays (h / s, θ) = z (sin α, cos α) from α = 0 to π, solving for m and z. The initial angle is acos(1 / (rκ)). The two limiting rays solve for the cusps. A common cubic interpolation of X and its two preimages uses α as the Edge parameter. At each cusp X is stationary in α. The fitted Curve gets a nonzero tangent along the end chord with at most one fitting tolerance of travel over one interval.

### Acceptance and cost

Check the distance to the entire path of centres to exclude a ridge covered by a third ball. Check that the Curve and both PCurves agree at the stations, midpoints and quarter points and that the preimages lie inside the contact interval. At every fit knot where the section fails to advance, intersect both PCurves with the section line. The two cuts must leave positive forward motion over both remaining arcs. At a cusp the exact motion vanishes. Count each shared endpoint once and accept a stationary end only if its fitted backward speed multiplied by the width of the two adjacent spans is within linear resolution. These checks sample along the band. The minimum over each retained arc is evaluated over its full angle range.

With K fit spans and N ridge intervals, divided differences cost O(K) per Newton evaluation in the worst case. The number of iterations and refinements is bounded. Validation also visits the spans for distance queries and tests the reversing sections against the prepared PCurves. The extra storage is O(K + N), including the knot list, stations and interpolants. The solver runs only after a fold was detected and the analytic apex check failed.

### When an open band passes a tangent end

A tangent end of the selected Edge supplies a candidate limiting ball. Let d be the signed radius along the normal of the fundamental forms of one support. At a principal curvature κ towards the centre, the second derivative of half the squared distance to the centre along a unit tangent is 1 − dκ. Beyond the corresponding centre of curvature this is negative. The support enters the limiting ball even though their tangent planes agree. A rolling band can still pass this end and meet the adjoining Faces with separate contacts.

| March towards the limiting ball | Construction |
|---|---|
| Reaches the limit | Keep the tangent end |
| Reaches its minimum step and a support bends inside the ball beyond linear resolution | Release that end and march to the normal plane of the Edge from the interior |
| No curvature proof, unresolved step budget or other failure | Preserve the failure |

The contact search on the Edge still takes precedence. A contact can meet the Edge before the proposed tangent end and give the band an earlier boundary. The retry uses the same radius and the same two supports. Growing at the interior station avoids starting a section on tangent planes. The spine orders the two contacts through the extension even if one passes the shoulder. The Edge alone cannot establish where the band ends. The adjoining Faces must trim the band into closed Loops, and the band must still pass the fold check. A trial split at a proposed run-out requires that end to be reached.

This adds at most one march per released end and two curvature evaluations to decide each release. A Loft whose limiting curvature radius is about 10.97 mm exercises both regimes. A 10 mm round runs out at the tip. At 20 mm the two adjoining Faces trim the open band.
