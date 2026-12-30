# Topology optimization

The [Optimize Topology feature](features.md) keeps the source solid and creates a second Body. The objective is to minimize compliance, the work of the applied loads on the solved displacement. A single equilibrium includes every load. A lower compliance means a stiffer structure for that combination of loads. With a mass limit alone the search maximizes stiffness at the requested allowance. Adding a stress or displacement limit makes the allowance a search variable. Among the feasible Bodies it has tested, the solver chooses the lightest and breaks a mass tie by stiffness. Any explicit mass limit still applies. The discrete search cannot certify a global optimum.

## Editing a study

Choose the source Body, material parameters and resolution. A printed orthotropic material uses the build direction for Z and a print path for X. Its elastic constants belong to these material axes. The build direction in a manufacturing constraint is a separate choice. The sample values in the material selector need to be replaced with measurements for the material and process.

Required and excluded regions can each use several Bodies or an offset from selected Faces. The search measures the offset from the trimmed Face, including its rim. The finished Body uses the thickened Face, with round joins where selected Faces share a concave Edge. Only the part inside the source participates. A required site cannot also be excluded. Fixed supports and loads use Faces on the source. Normal force requires a plane. Pressure acts inward along the surface normal for a positive value. A torque distributes a couple about the loaded centroid with zero resultant force. The direction of a circle uses its axis.

The most restrictive limit of each kind applies. A mass percentage refers to the source solid. A stress percentage refers to the specified tensile strength. Displacement is a magnitude. Display units are stored with the input. The structural kernel uses mm, N, MPa and kg. The intermediate values refer to the current equilibrium. Only the final values refer to the accepted manufactured shape.

An incomplete or failed setup can be stored in the tree. Editing upstream geometry defers affected studies. Run optimization explicitly to replace results. Opening a saved part can reuse a matching design and displacement after checking the discrete problem, geometry and residual. An edited control cage defines its own shape and is reanalysed. Its measurements may violate the original limits.

## Resolution and shape

The automatic control selects a nominal number of intervals along the longest dimension. Manual volume gives a physical sampling pitch through the cube root. End intervals fit the source. The reported voxel dimensions describe the sampling lattice. The reported analysis dimensions describe the elements used for verification. A fine lattice can use several samples per displacement interval. The search can use fewer displacement unknowns again. Grading and fitted planes keep resolution at selected features. The kernel rejects an unrepresentable size or a region that cannot be sampled.

If a selected Face has no boundary samples, the Cartesian grid bisects intervals that meet its bounding box. Automatic resolution refines all three directions. Manual resolution first refines the directions in which the Face spans at most one local interval. If none of these intervals can split, it tries all directions. Each split also applies at its mirror image. Coordinates are shared across the full section to keep neighboring elements conforming. Graded intervals and subsequent bisections use the same integer width scale, so elements share a stiffness matrix only when their three widths agree. A polar grid cannot use these Cartesian cuts.

| Constraint | Rule |
|---|---|
| Mirror | Reflected groups share a material variable. The fitted grid includes the reflection plane. |
| Rotation | Periodic angular samples share variables across the requested number of sectors. A repetition count constrains the design without prescribing the topology of one sector. |
| Extrusion | One variable spans the section along the selected direction. Intersecting the resulting sweep with the original solid restores transverse cuts. |
| Printing | Project densities onto supported layers. Check the maximum downward inclination from vertical on the manufactured surface. Only the flat bed is exempt. The default angle is 45 degrees. If the surface check fails, a stricter discrete support relation can be tried. |

A shape constraint needs a compatible grid and source. An unavailable combination fails explicitly. Kept regions, fixtures, loads and forbidden regions apply to the whole symmetry group.

### Load paths in printed layers

When no adjacent column can support a new layer at the selected angle, each occupied column continues down to the bed. The search also connects free material to prescribed material within a layer wherever the initial design permits that connection. This limits the search to paths that get one cell closer to a prescribed region at every step. The search can choose between equally short paths. This restriction can exclude longer curved load paths.

| Layer component | Search rule |
|---|---|
| A neighboring column can support an overhang on the grid | Pool unsupported densities with the strongest available support below. |
| Only the same column can support a layer, and a prescribed region is reachable in that layer | Apply the support below and a second density bound from the strongest neighbor closer to a prescribed region. Ties use grid side order. |
| Only the same column can support a layer, without a prescribed region in the component | Use the support below. |
| An extrusion already ties the complete column together | Retain its shared variable. |

A breadth-first traversal from all prescribed samples supplies distances within each plane. A sharp cell exchange has to leave a valid route in every affected layer. Removing a tip can expose earlier candidates in the ranking. The search revisits the remaining candidates until it reaches its allowance or no further removal succeeds. The traversal needs linear storage and time in the number of grid cells. Each additional pass visits only the ranked candidates and checks connectivity in batches.

On a uniform print grid, a height change larger than the full cubic support separates adjacent observations. Smoothing stops across that step. The regular graph blends a shoulder. A rise exceeding three full supports has space for two turns and a wall between them. The fit inserts two extra control rows on each side, spaced by one verification sample interval. Those rows cross the entire sheet. Away from the jump their heights follow the local slope in each direction with a convex weight towards the adjacent sample. The control grid stays ordered across consecutive changes, including ribs one cell wide. The finished Body is checked for bed contact, overhang, mass and equilibrium.

## Continuation and connectivity

Cubic splines describe the continuous material field. The finite element model uses trilinear solid elements. A graded element scales stiffness with the cube of its material fraction plus a residual stiffness near void. The gradient of each design move comes from the solved strain energy and the integrated spline basis. Density projections return the corresponding derivative to all contributors. The following decisions use the current displacement space and the current mass allowance.

| Observation | Next action |
|---|---|
| Initial full design | Take a small first reduction if less mass is required. |
| New mass level | Hold the allowance to obtain comparable equilibria. Require two successive small changes while the mesh is growing. |
| Large change in compliance or integrated material transfer | Continue redistributing material at constant allowance. |
| Both changes small | Reduce the remaining mass in proportion to the observed settling speed. A step takes at most five percent of the present allowance. Stop reducing at the requested bound. |
| Disconnected material | Release displacement nodes in the cells along the separation and the first layer of the gap. Couple a free component to a route through the gap. A detached prescribed region requires a solid bridge. Rebalance the field and check connectivity before solving. |
| A free group has crossed into void and the remaining cuts fit within one sweep | At the next accepted mass decrease, halve the spline spans once by exact knot insertion. Use this window for separate cuts. |
| Final allowance | Insert knots if still on the coarse lattice. Start the projection sequence at the current material distribution. |
| Separate cuts, or a print that has needed a bridge | Compare pairs of solves at the same exponent. Once changes in work and material are both small and the newer solve released no new displacement nodes, double the exponent up to sixteen. Start a fresh comparison at each level. |
| Other coupled updates | Spend four moves at each intermediate projection. |
| Full projection | Require four consecutive small changes at the tighter final tolerances. |
| Stable sharp field | Evaluate connected solid candidates with the void elements removed. Backtrack the exchange size when compliance stops improving. |
| Search budget exhausted without settling | Report a convergence failure. The setup remains editable. |

The solver separates removal from redistribution when the initially free volume exceeds the combined volume of fixed, excluded and out-of-stock cells on the sampling lattice and there are no build-support inequalities. By partition of unity this compares the integrated spline weights inside and outside the free design. The comparison uses physical volume on graded and polar grids. The rule is a heuristic. When missing or fixed support dominates, independent cuts can starve narrow webs at stock boundaries. Such grids and ties keep growth available during each cut. Measuring the two volumes adds one linear scan at initialization and a flag per study.

A separate reduction and an exchange solve different constrained problems. The reduction can only decrease each control. It leaves the direction history of exchanges intact. The next equilibrium measures the new load path before any control grows. On the fixed allowance, a direction reversal halves the local move radius. Growth in response to a required cut therefore does not count as a reversal of that cut. The bounds apply to the spline update. A subsequent balance and connectivity projection can still move material to a prescribed region or a bridge. In a supported build the layer inequalities can require growth in another layer during a cut, so growth and removal share one damped update.

The early refinement test compares the remaining reduction with five drops of the current absolute size. Five is the number of maximum undamped moves across the control range. At the fastest reduction this window spans a quarter of the current mass. It narrows when redistribution is slow. An opening is measured on the connected field of an initially available group. Excluded sites cannot trigger refinement. Bisection preserves the current field and clears the direction history because the supports of the new controls differ. The solver keeps the original sampling grid.

At equal allowance the relative transfer is the sum of absolute density changes weighted by group mass, divided by twice the current mass. Each transfer has a source and a destination. The change in work is relative to the preceding equilibrium. For continuation both magnitudes have to be within the fourth root of the equilibrium residual tolerance, about 3.16%. At full sharpness the limits are 0.1% for work and 0.5% for transfer. Each comparison uses the latest pair of solves at the same exponent. The final equilibrium on the reconstructed Body remains a separate check.

The intermediate contour is the midpoint of the two density phases. Only a shared element side counts as a connection. A gap search minimizes the volume needed to reach the contour, then the number of cells, then the cell index. A component and its path receive a common volume-weighted value. The next equilibrium can increase or decrease both together. This operation preserves the unsharpened volume and the subsequent scalar balance restores the mass of the sharpened field. When a prescribed region is disconnected, only the missing route is tied to the prescribed density for that equilibrium. The solver searches for bridges again on the next step. The binary design must be a single connected solid.

A bridge imposes equality for the rest of the current equilibrium. A build constraint imposes an inequality. For example, an upper layer denser than its base shares an average with the base during projection. If a bridge then fixes the base at full density, the upper layer can return to its own density. When a gap appears, the solver adds the bridge equalities, samples the current spline again and checks the support inequalities from scratch. Only constraints still active share a sensitivity. A print that has required a bridge uses measured settling to time subsequent sharpening because the set of supported cells can change at fixed mass.

Each new gap joins previously distinct sets across the contour. For N samples there are at most N − 1 such merges. The solver allocates a disjoint set table on the first gap, using nine bytes per sample on a 64-bit target. Each new projection evaluates the spline again, applies the accumulated equalities in a near-linear scan and repeats support and volume balance. The table is released after the equilibrium.

Local equilibrium corrections act at independent fine nodes. Fixed nodes and nodes already represented by a coarse vertex remain in the base solve. The combined operator includes both directions of the coupling between the coarse shape functions and the independent nodal motions. New local degrees of freedom start at zero correction, which preserves the last displacement as the starting estimate. Residual refinement can also subdivide intervals in the background grid.

For a grid of N cells, a component flood takes linear time and memory. When components separate, a priority queue visits at most N sites per component in O(N log N) time with linear reusable storage. Fields and the element operator use storage proportional to the active grid and the number of distinct element templates. The elapsed time estimate changes with redistribution speed, refinement, the linear solve and the cost of constructing the Body.

In a swept section, each independent control moves material across the whole depth. During the scalar multiplier solve the previous trust radius scales each control's volume derivative. This makes an exchange at fixed allowance conserve the linearized volume after local damping. The next move uses the radius updated for the current direction. Volumetric controls use the new radius immediately to damp local reversals. In both cases the projected volume is rebalanced before equilibrium.

## Searching for an allowable mass

With a response limit and a binding mass cap, the solver first establishes load paths at that cap. Without a binding cap it reduces the allowance towards the mass of the mandatory regions. A mechanical bound stops the reduction. Once the projection reaches full sharpness, an excessive response calls for a search over mass even if the material is still moving. Each trial fits a sharp design and analyses the resulting Body. Its mass comes from the resulting volume. Its displacement and stress come from integrating the actual Body, including the stock and material tools.

| Trial outcome | Next action |
|---|---|
| All limits satisfied | Keep the better measured result and try a smaller allowance. |
| Mass exceeds the cap | Lower the upper bound. |
| Stress or displacement exceeds a limit | Raise the lower bound. Refine the linear solve first if a value falls within one relative solver residual of its limit. |
| No buildable surface or verified equilibrium for this trial | Keep the last feasible Body and try more material when a larger allowance is available. |
| No distinct projection between bounds | Test the inclusive upper endpoint if needed. Start local removals from the best verified Body. |
| The bracket closes without a feasible contour below the mass cap | Restart removal on the full admissible blank. Rank exposed material by elastic energy and update the order after each accepted change. |
| A removal from the blank still exceeds the cap but meets every response bound | Keep a lighter proposal as the basis for the next removal. It cannot become a result until the mass also meets the cap. |
| Removal improves measured mass and satisfies all limits | Keep it and grow the next step up to the exchange allowance. |
| Removal fails to improve the result | Halve the step down to the lightest free group. Stop if no distinct lighter proposal remains. |

For a stress or displacement bound, the verification mesh bisects every interval if all eight children per element fit in the direct analysis budget and the polar stiffness template budget. The splitting preserves the design grid, frame, supports and load resultants. It applies to each trial solid and to subsequent cage edits. Larger grids retain their existing verification spacing. The extra integration can cost up to eight times as many cells per trial before accounting for boundary samples and solver iterations. The verification mesh and the design mesh both enter the saved equilibrium identity.

The bracket follows the same ordering of the spline field. A change in the topology of an opening can change stress discontinuously. The subsequent local search uses the energy distribution of the current incumbent. Rejected trials cannot replace it. The selected Body undergoes a final verification before its equilibrium is saved.

## Result and verification

The feature stores editable subdivision control geometry. The search grid describes material samples. A control point can extend outside the design space because the final trim applies to the limit surface. Rebuilding an edited cage applies the same stock and material cuts before measuring the result.

### Free volumes

An optimized Cartesian volume with loads, fixtures, optional mirror constraints and any required or excluded regions has one closed control cage. Its Edges are smooth even where a web branches, turns inside a hole or crosses a mirror plane. The cage has no corner tags. Intersection with the original stock and its symmetry images supplies the stock rims. After clipping, the solver unites required material with the fitted volume and subtracts excluded material. These operations preserve exact tool Faces such as a bore wall or the outside of its required sleeve. Free portions of the web meet on the same limit surface throughout the Body.

| Design or construction | Fit |
| --- | --- |
| Uniform free volume with room for a full cubic support at twice the pitch along every axis | Group interior intervals in pairs and fit the shared corners from the original observations. |
| Pairing joins two sheets at an Edge or Vertex | Restore the fine intervals on each side of the pinched node, including mirror images, and check the new grouping. |
| Pairing covers a resolved slot | Split the pairs spanning the slot along its normal and repeat the check. |
| Pairing covers an entire interior neighbourhood of air | Restore the three intervals at the centre sample and repeat the check. |
| The SubD limit has a folded or collapsed patch | Reduce displacement locally around its controls and all their mirror images, then check the entire surface again. |
| A projected net fails the limit conversion, stock or material trim or Face checks | Reduce the projection step on that lattice and check each trial again. |
| No further pair can resolve a conflict or the fitted net exhausts the checked trials | Retry with one interval per sample on all axes. |
| Graded or smaller free volume | Use the original intervals directly. |
| Integration of a fitted free volume loses a load node or a sampled attachment | Refit once with extra material backing the contact cells and repeat the same integration checks. |
| A contact remains unsupported on the second fit | Reject the candidate as disconnected. |
| Full blank, swept section, print or polar grid | Use the corresponding constrained construction below. |

Initial pairing is symmetric about each midplane. A group is occupied if it contains any material so a thin strut still contributes. Each control node has eight incident octants. The same occupancy patterns as in the material search detect four-way Edges and isolated diagonal contacts in the material or its complement. A void sample surrounded by six empty neighbours must keep at least one empty interval in that neighbourhood. A straight slot one or two samples wide also stays open when the same separation occurs at its four lateral neighbours. Pairing can suppress smaller interruptions.

Collect all marks on a single occupancy before splitting pairs. Each split restores a complete grid plane, keeping quads conforming across the web. Under a mirror constraint the reflected interval receives the same split. The unmarked intervals keep both end planes. Every new pass restores at least one plane from the original grid and all fits use the same fine sample values. A failed full-resolution fit returns a construction error.

Each exposed sample measures one coordinate of the four incident controls. Where the field brackets the interface, linear interpolation locates the crossing between the two sample centres. The crossing can move into either interval by at most a quarter of its width. After a discrete exchange without a bracket, the common side supplies the measurement. Each shared control takes the mean along each measured axis independently.

A missing neighbour outside the stock gives a clearance measurement. The fit extends half a control span past the first missing sample or the grid boundary. A fitted box uses half a fine interval. The target at a required site includes at least one fine interval of clearance. At a turn where a stock wall reaches the bounding box, the paired fit doubles the stock displacement to cover the rounding at the rim.

Controls on aligned fixture and load patches stay fixed during smoothing. At a stepped pad, lateral clearance can carry one of these controls onto its neighbour. The limit conversion identifies the affected quads so the correction stays local. The reconstructed volume must still pass the same contact, mass and equilibrium checks.

An attachment can fall between grid planes. Even with the contact cell present, a rounded lip can leave the actual fixture or the support of a load basis function outside the trimmed Body. A successful integration keeps the original fit. On loss of contact the second fit fixes the controls of each contact side at their measured targets, including symmetry images. At a free side of a contact cell it adds one local cell width of backing before fairing. This covers the distance from the cell centre to its side and the same distance into the adjacent cell. Opposing walls each get at most one quarter of the available gap. This bound applies to the targets. The final acceptance test still uses the trimmed material. A heavier result goes through the same mass correction as any other candidate. Edited cages retain their requested positions.

The additional fit uses one byte per sample for the contact sides and one reusable stack for their symmetry images. Each free side examines the intervals within four local cell widths. The first failed integration releases its solid before the second fit. The solver keeps the integrated stiffness operator and occupancy mask with a verified candidate so the final solve uses that exact discretization. In a search with response limits one incumbent can remain in memory alongside the current trial. Restoring a checkpoint repeats the same selection and residual check.

Each fairing pass uses the same previous positions at every moving control. A forward and reverse Laplacian step suppress alternating steps. After each pair the fit moves one eighth of the net diffusion step towards the observations. Opposite sides of one-interval webs and slots share a correction for contraction beyond an eighth of their original control interval. Expansion is free. The resulting net fixes the connectivity, normals and movement bounds for surface diffusion.

#### Removing steps on free sheets

Surface diffusion smooths changes in signed curvature. A constant curvature estimate gives zero motion, including on a uniformly sampled cylinder. Every moving control travels along its initial normal, computed from the sum of the incident polygon area vectors. The estimate is the normal component of the offset to the mean of its neighbours, divided by the mean squared Edge length. All controls sample the same positions before any move.

| Condition | Effect on diffusion |
| --- | --- |
| Protected control, unresolved span or unresolved projected area | Hold the position and omit its exchange links. |
| Exactly one endpoint has a stock clearance observation | Omit the link so clearance beyond the trim cannot drive an exchange with the inner sheet. |
| Normals perpendicular within resolution or pointing more than a right angle apart | Omit the link across the turn. |
| Other Edge between moving controls | Exchange the difference of the two curvature estimates, weighted by the squared cosine between normals, half the harmonic mean of the squared spans and the smaller projected area per neighbour. |

The endpoints receive opposite contributions. Dividing each sum by the projected area at that control balances the area-weighted normal displacements before clipping. On a regular sheet a mode with normalized Laplacian eigenvalue λ retains a fraction 1 − λ²/8 per step. Over 96 steps a ripple with a period of six control Edges loses more than half its amplitude. A wave twice as long retains more than 90 percent.

Diffusion limits cumulative travel to one eighth of the shortest incident Edge. Across a one-interval tie each side can use at most half the clearance above half an interval. A tighter tie permits no further motion.

#### Fitting the limit sheet

Shallow slopes can have many control intervals between steps. To estimate shape across several steps, evaluate the native smooth SubD limit stencil at each free control after diffusion. Each such sample centres a local fit. The unit normal and projected areas come from the same rings as diffusion. The physical scale comes from the requested voxel pitch p, shared by both lattices.

| Condition | Effect on the fit |
| --- | --- |
| Protected, unresolved or stock clearance control | Hold this control and stop the neighbourhood walk here. Its position still enters adjacent SubD stencils. |
| Sample at or beyond the support radius R, or normal turned by at least a right angle from the centre, within resolution | Stop this path. Only samples reachable through accepted neighbours participate. |
| Singular fit, including a single isolated sample | Omit this patch. Samples with no contributing patches remain fixed. |
| Resolved fit | Distribute its signed residuals to all its samples. Blend overlapping estimates before moving any control. |

In coordinates (u,v,h) of the centre's tangent frame, scaled by R, fit h = a + bu + cv + du² + euv + fv² + gh². The final term allows a circular section to keep its curvature through a wide turn. The weight is the projected area of incident quads times (1 − r²/R²)⁴ times the squared cosine between normals, where r is the distance between limit points. On an infinite plane this radial kernel has variance R²/12 along each axis. A standard deviation of eight pitches covers half of a sixteen-column step. Penalize g² by half the total weight times (p/R)⁴ so the term remains determined even on a plane.

Each patch contributes its fitted height minus the observed height, in physical units. Use the same spatial and angular weights in the blend with the area of the patch centre. Scale the contribution by 1/(1 + A⁴ + E⁴). A is the area of an eight-pitch square divided by the weighted area of the patch, counting four quads per regular node. E is the penalized mean squared height error in units of (p/2)². This gives little influence to a narrow strip or a region whose shape varies too much for one quadric. The denominator of the blend includes the full weights, so weak evidence leaves the samples closer to their initial positions.

Two simultaneous corrections along the control normals bring the limit points toward the blended targets. Each corrects the residual left by the current cage. The total additional travel is bounded by half the pitch, half the local RMS Edge length and the remaining tie clearances recomputed after diffusion. The projection fades into a fixed rim. Start with a scalar of one at every free sample and hold every other control at zero. Apply the native limit stencils six times. On a regular sheet this spreads the influence of the rim with variance two along each axis. Multiply each bounded displacement by the fourth power of the resulting scalar. At a straight pinned row this leaves about six percent of the step on the first free row and the full step more than six rows in. The fit changes neither connectivity nor sharpness.

When the limit conversion names a folded or collapsed patch, seed its cage corners and all their mirror images. Take half the displacement back towards the lattice at the corners and their immediate neighbours. The next two rings receive three quarters and one quarter of that correction. Controls four or more Edges away keep the full fit. A control can participate in three halvings and one final return towards the lattice at the same ring weight. Later failures on disjoint patches have their own budget. A conversion that still fails with no remaining motion rejects this trial.

A trim curve passing close to a chart corner can leave an Edge shorter than its minimum size. A failed trial is discarded together with its private World. Try seven eighths of the projection to move the crossing while retaining most of the correction, then half, then diffusion alone. Each trial interpolates the same two sets of positions on the same lattice. Stock clearance and protected controls have no projection displacement. Each trial repeats orientation, trimming and Face checks. The first passing cage becomes the candidate for mass and equilibrium checks.

Trimming and clipping can change volume. In a mass-limited search the target for the fit is the smaller of the requested cap and the discrete mass of the accepted groups. When the measured Body falls more than one percent short, the fitter tries to recover material by moving only free projected controls outward. Each normal displacement stays within the unused projection travel, including the clearance for narrow slots. The fitter applies the same mobility as the projection to taper this motion into fixed rims. The first trial divides the missing volume by the projected area of the free controls. Each control contributes one quarter of its incident projected quad areas weighted by its mobility. Up to two further steps use the secant of the measured response after all trims. A failed trial spends a step on a retreat by one eighth or one half of the proposed motion. The steps aim halfway into the one percent band to allow for curvature. Keep only a checked, heavier Body below the target. An invalid fit, a vanishing rate of growth or exhausted travel leaves the best checked Body intact.

The optimizer checks mass and equilibrium on the finished Body. Restoring a saved study checks the fit version and sums accepted groups in the same order as the initial reconstruction. Explicit cage edits go straight to reconstruction and analysis.

For N fine cells and P pairing passes, finding a conforming lattice takes O(PN) time and O(N) space, including one byte per control node for the octant test. P is at most one plus the number of initial pairs across all axes. On a 64-bit target the mirror links take 16 bytes per image beyond its representative. A failed limit conversion needs two eight-byte entries per control for the retry counts and ring numbers. Each retry scans the cage a constant number of times before another full conversion. A successful first conversion needs neither array. In the worst case the conversion can report a different isolated failure each time, with at most four retries per control.

For N sample cells and B exposed sides, constructing the net needs O(N + B log B) time and O(N + B) storage. Diffusion reuses the position scratch buffer for normals. On a 64-bit target the stock flag and optional index take 17 bytes per lattice node in separate arrays. Diffusion reserves 96 bytes per moving control and 24 bytes per net Edge for the exchange links. Each pass takes O(B) time without further allocations. The links are released before fitting. The fit reserves a 104-byte sample, an eight-byte visit marker and space for one 80-byte queue entry per free control. For S total visits to samples across all supports the cost is O(B + S), including a fixed seven-variable system per patch. S can be quadratic in B if the entire net fits inside one support. Two scalar buffers for the transition replace the queue and visit markers. The projection origin, motion, travel, area and index take 72 bytes per free control on the grid and again while mapping them to cage vertices. Each lattice can require up to four trials on the same fitted net, each including the stock trim and any material tools. Mass recovery can add three measured trials, with at most one trial Body held beside the current best. Extraordinary Vertices can produce several limit patches per control polygon, so the finished Face count can exceed that of a swept profile.

### Constrained profiles and thickness

A section can use a swept cage. A print or polar grid with varying thickness can use a second editable control net intersected with the profile. A general solid uses a surface cage. Sharp boundaries and retained analytical Faces participate in the boundary representation. A local turn at a rim can have disjoint layer samples in neighboring columns. A short free gap can lie within the support of the cubic basis. A transverse row that carries the full interval establishes a solid return around the rim. A row that carries both tips across the same two columns with an empty layer between them identifies two separate walls. A separate pair of sheets can follow each resolved internal split. The fit checks the actual intersections, including mask cuts. The solver can move free sheet endpoints inward by up to half a layer to correct excess mass before removing more cells. A graded grid starts with the mean cell volume and corrects that estimate using the measured mass after all trimming. Protected columns keep their heights. A print can retain its entire base while moving the opposite end within a free top layer.

For a kept cylindrical bore with two complete circular ends and transverse openings, the kernel can build the annular wall between the ends and recut the crossing holes with the source. This preserves the circular wall around the openings. The construction is restricted to studies without competing exclusions. Other Face tools follow the trimmed Face.

A swept section first fits one cubic rim per loop. The cap triangulation carries extra support controls at a triangle with two consecutive rim Edges and at corners of folded patches. The wall retains its curve throughout these changes. A full support strip remains available when the local fit cannot close.

Two steep walls can meet at a shallow column on the rim of a print. The fitter examines the higher neighbour along each transverse axis. The corner is eligible if both walls rise more than one full cubic support, neither needs explicit wall rows, and one side of the column is empty. On a free end within one support radius of the bed, bring the corner to one radius below the lower of the two walls. This rounds the inside turn without adding control rows. Measure the closed solid after the ordinary mass correction. If the trim fails or the result exceeds the cap, fit the original observations.

The roof above a thin printed web can lose much of its section in the fit. On uniform rectangular stock with no exclusions and one pair of sheets, the fitter can restore up to one layer at every free end within one cubic support radius of the bed. The added layer must stay clear of the opposite stock plane. The fitter tries the whole set together to preserve symmetry. Both the added cell mass estimate and the measured result after all cuts must fit the lesser of the discrete design mass and the specified allowance. With insufficient space, mass or an unsuccessful trim, the original fit stays in effect. The final equilibrium uses the accepted geometry.

For one pair of independent sheets the fitter can omit redundant rows of controls. It bounds every affected height by an affine strip on both sheets. The common lateral lattice and the nonnegative cubic basis bound the graph change to one eighth of a verification sample interval. Multiple sheets meeting inside the solid keep a common lattice through the joint fit.

The regular thickness lattice has one control interval per two columns. For a stack of more than two bands on uniform stock without excluded regions, count all control quads including the external collars. When this exceeds half the preview budget, the fitter tries a compact representation first. During mass correction two such tools can coexist. The compact lattice in this case uses one interval per three columns, with at most one intervening sample included through diffusion alone. The projected joint conditions still sample every occupied column. If this fit fails, try the full lattice within the preview budget. For smaller stacks the order is reversed.

| Web geometry | Treatment |
| --- | --- |
| A periodic web connects two complete retained cylindrical walls on a uniform annulus | Use radial rows and a closed angular direction. The final trim restores the two analytical cylinders. |
| A full-height annular wall borders an opening | Extend the neighboring web into the opening independently of the wall. Keep the two heights of the wall fixed. |
| A single missing free layer interrupts a web column | Span the interruption within the graph support. A protected gap or deeper split requires the general fit. |
| The inner collar reaches the axis or the web cannot be trimmed | Use a general control cage. |

Subdivision surfaces can require many Faces around extraordinary Vertices and complex branches.

### Fitting the wall of an opening

A column through the thickness can contain several intervals of material. The fit distinguishes a separation in the design from an internal joint introduced by splitting a continuous interval between several sheets. The following rules apply in order.

| Observation | Construction |
|---|---|
| A gap lies entirely in stock or exclusion cuts that the final Boolean will reapply | Continue the interval through the cut. The analytic tool restores the opening. |
| Several short gaps occur within two control intervals of a graded or compact fit | Combine intervals by width and first moment if the continuous field and neighbouring sections admit a connection. Leave required and excluded samples intact. |
| Separate walls end in adjacent columns and a single thin tip overlaps one neighboring wall | Extend the opposite wall only over the common depths of the neighboring observations, at least two control intervals from the tip. Centre the extension and limit it to the tip width, rounded outward for parity. |
| The supporting walls disagree, or a required sample, exclusion or stock cut lies in the extension or gap | Retain only the measured interval. |
| Two bands in a single interval separate at the column centre | Evaluate the cubic basis there and move the two inner sheets towards half a layer of overlap. Limit the motion by the adjacent sheets. Leave exterior heights unchanged. |
| A reflected stack at regular spacing has a central opening and all other joints close | Try a regular periodic strip around the opening. Build the outer envelope as a positive component and orient the strip inward. |
| A second opening is resolved, the strip lacks clearance or the resulting trim fails validation | Fit the original pairs of sheets with the joint corrections. |
| A regular stack remains overweight after its free endpoints have retreated | Sample every column boundary when the refined stack fits in half the preview budget. Keep it only if the resulting mass falls. Otherwise the coarser fit determines the next design correction. |

The projected centre on a graded grid is located by inverting the monotone cubic coordinate on each axis. A centre beyond the regular portion uses the nearest regular end common to all bands. A preserved side wall interrupted by a stock cut uses a surviving sample for its Face label. The cut is reapplied to the finished sheet.

On each projected axis the strip follows the widest continuous interval of empty midplane samples at each station. Ties prefer more columns with occupied walls on both sides, then the greater starting coordinate. Each turn needs one control span, so a clear interval needs at least four cells. A connected group of sixteen missed columns has the area of a separate resolved opening. Between admissible axes the one covering more split columns wins, with the first projection axis taking an exact tie.

The tip curves and the distance between walls are fitted with a bending penalty on the control lattice. The tip bounds are checked at the original sample centres with the cubic basis. A row approaching a turn continues around the opening and back along the opposite wall. Each interior control there has four neighbours. The two sides share a tangent at the turn. The caps lie beyond the stock. Rebuilding an edited thickness cage unites the outward components and then subtracts the inward components before intersecting with the profile. A sharp rim at the intersection remains a selectable Edge.

The periodic strip uses one correction of the distance between its walls. At each projected column the cubic interpolation of the two tips gives the local span. The column centre maps into that span. Each residual is the observed half-gap minus the fitted half-gap. Both wall positions move by equal and opposite amounts, so the centre plane stays fixed. The surface fit adds no control points in this step.

| Observation | Use in the correction |
|---|---|
| Empty column or a single interval crossing the centre | No measurement of the central gap |
| Column within two control spans of a tip | Keep the fitted turn and its tangent controls. The transverse coordinate is nonlinear here. |
| Two opposed walls on the regular part | Distribute their half-gap residual to the sixteen neighbouring controls with the same cubic weights used for evaluation. |
| Total weight below one at a control | Use the accumulated residual directly so a nearly unsupported control receives only a small motion. |
| Total weight at least one | Use the weighted mean residual. |

The nonnegative cubic basis sums to one. Its weighted sum of squared control movements bounds the squared surface movement at the observation. This gives a diagonal bound on the least-squares curvature. One step using these diagonal weights recovers thickness lost in smoothing without iterating towards a fit of every individual cell. The half-gap stays at least half a layer from the centre and the stock planes on the corrected controls.

The fit uses linear storage in the projected samples and sheet controls. Evaluating a cubic support takes a knot lookup logarithmic in the span count and constant work on the local weights. Ordered insertion of cage Edges, subdivision and solid operations follow the fit. Smoothing changes the local material distribution. The final mass and equilibrium checks use the trimmed Body.

### Checking the finished Body

An initial result, a saved equilibrium and an edited cage use the same contact checks on the finished Body. A cell near the end of a retained Face can lie inside the search distance and outside the thickened Face. Such a cell may be empty after trimming. The check follows the samples that transferred loads and fixed supports from the selected Faces.

Every node with a nonzero applied load must belong to at least one element with material. Each boundary sample then needs both material and a connection to the displacement field.

| Material near the sampled element side | Contact check |
|---|---|
| The outermost layer of integration samples contains material | The element supports the contact at the analysis resolution. |
| That layer is empty and no node of the side belongs to an occupied element | Reject the disconnected contact. |
| That layer is empty but a node of the side belongs to an occupied element | Check the original projection onto the source Face. It must lie on or inside the finished Body. A curved seat can pass through an adjacent element. |

The displacement limit uses the maximum on occupied material. In an uncut element the maximum occurs at a node. On a trimmed element each material box has eight corners in the natural coordinates of the parent element. Trilinear interpolation expresses the displacement inside that box as a convex combination of the corner motions. Their largest norm therefore gives the maximum on the box. The field display projects requests onto the same occupied boxes. In polar elements it projects onto the two chords and the angular sides of the actual subinterval. These operations are linear in the number of integration boxes for one element and share the boxes with the quadrature rule.

The measured volume of the reconstructed Body determines its mass. Excess mass triggers a correction and a new measurement. The final equilibrium integrates the occupied portion of each element against the finished boundary. The stress and displacement displays use that solution. These are linear elastic estimates. Peak stress can be sensitive to load idealization, fixture corners, sampling and the resolution of thin members. A single equivalent stress and tensile strength do not predict every failure mode of an anisotropic print. Check engineering decisions independently.
