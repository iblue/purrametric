# Topology optimization

The [Optimize Topology feature](features.md) keeps the source solid and creates a second Body. The objective is to minimize compliance, the work of the applied loads on the solved displacement. A single equilibrium includes every load. A lower compliance means a stiffer structure for that combination of loads. With a mass limit alone the search maximizes stiffness at the requested allowance. Adding a stress or displacement limit makes the allowance a search variable. Among the feasible Bodies it has tested, the solver chooses the lightest and breaks a mass tie by stiffness. Any explicit mass limit still applies. The discrete search cannot certify a global optimum.

## Editing a study

Choose the source Body, material parameters and resolution. A printed orthotropic material uses the build direction for Z and a print path for X. Its elastic constants belong to these material axes. The build direction in a manufacturing constraint is a separate choice. The sample values in the material selector need to be replaced with measurements for the material and process.

Required and excluded regions can each use several Bodies or an offset from selected Faces. The search measures the offset from the trimmed Face, including its rim. The finished Body uses the thickened Face, with round joins where selected Faces share a concave Edge. Only the part inside the source participates. A required site cannot also be excluded. Fixed supports and loads use Faces on the source. Normal force requires a plane. Pressure acts inward along the surface normal for a positive value. A torque distributes a couple about the loaded centroid with zero resultant force. The direction of a circle uses its axis.

The most restrictive limit of each kind applies. A mass percentage refers to the source solid. A stress percentage refers to the specified tensile strength. Displacement is a magnitude. Display units are stored with the input. The structural kernel uses mm, N, MPa and kg. The intermediate values refer to the current equilibrium. Only the final values refer to the accepted manufactured shape.

An incomplete or failed setup can be stored in the tree. Editing upstream geometry defers affected studies. Run optimization explicitly to replace results. Opening a saved part can reuse a matching design and displacement after checking the discrete problem, geometry and residual. An edited control cage defines its own shape and is reanalysed. Its measurements may violate the original limits.

## Resolution and shape

The adaptive resolution derives the lattice from the computing time, as described under [Finite element mesh](#finite-element-mesh). The automatic levels select a nominal number of intervals along the longest dimension. Manual volume gives a physical sampling pitch through the cube root. End intervals fit the source. The reported voxel dimensions describe the sampling lattice. The reported analysis dimensions describe the elements used for verification. A fine lattice can use several samples per displacement interval. The search can use fewer displacement unknowns again. Grading and fitted planes keep resolution at selected features. The kernel rejects an unrepresentable size or a region that cannot be sampled.

If a selected Face has no boundary samples, the Cartesian grid bisects intervals that meet its bounding box. Automatic resolution refines all three directions. Manual resolution first refines the directions in which the Face spans at most one local interval. If none of these intervals can split, it tries all directions. Each split also applies at its mirror image. Coordinates are shared across the full section to keep neighboring elements conforming. Graded intervals and subsequent bisections use the same integer width scale, so elements share a stiffness matrix only when their three widths agree. A polar grid cannot use these Cartesian cuts.

| Constraint | Rule |
|---|---|
| Mirror | Reflected groups share a material variable. The fitted grid includes the reflection plane. |
| Rotation | Periodic angular samples share variables across the requested number of sectors. A repetition count constrains the design without prescribing the topology of one sector. All places for a new opening in a closed ring are alike, so it starts in the middle of the sector. A ring beside an opening is cut next to that opening. |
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

## Adaptive density optimization

The first equilibrium gives a reference for the plots. All loads enter one right-hand side. Every subsequent density step solves the elastic system for the material distribution at that step. The search uses the prescribed material volume from the start. A mass on the plot during this phase is the integral of a projected density. Manufacturing and verification use the volume of the finished Body.

### Finite element mesh

The mesh is an octree over the address lattice, a grid that only names positions. Eight root cubes span the longest side and the search starts at a quarter of a root. Each occupied leaf is a trilinear brick with internal bending modes eliminated by static condensation. Hanging nodes interpolate from the adjacent coarse brick and adjacent leaves differ by at most a factor of two. The tree resolves fixtures, prescribed regions and the boundary of the stock from the start. An elastic solve uses flexible conjugate gradients with a multigrid preconditioner whose finest product acts on element data.

A solve runs on up to four threads and has the bits of a solve on one; the matrices are built on up to eight. The block Gauss–Seidel sweeps of the preconditioner read the new values of the rows before them, so their rows are divided into chunks that end where a row is not coupled to its predecessor. Each chunk waits for the chunks whose rows it reads. The threads take the chunks by the earliest time at which enough threads could start them. On an adaptive mesh these dependencies let about eight chunks run side by side where the mesh is widest and fewer elsewhere, so that four threads take as long as eight with about 60 % of the processor time. Restriction and the finest product add at each node in the order of the rows and elements, and one thread adds each scalar product in the order of the components.

The density filter runs on the same threads. The element matrices, the coarse matrices of the preconditioner and the parts of a new mesh are divided into ranges of rows, elements or lattice planes. Each range is computed as on one thread and the ranges are joined in their order. The number of threads follows from the size of the mesh, up to eight.

The computing time is a budget of work. It counts seconds of a reference processor that runs one thread, computed from the elements and solver rounds of each step, and no clock is read. The same study therefore takes the same steps on the same meshes on every machine and under any load, and a faster machine finishes sooner.

| Work | Reference time |
|---|---|
| Density step | 3 µs per element, and 0.41 µs per element for each round of the equilibrium solver |
| Preview of a step with its transfer and drawing | 30 ms |
| New mesh | 3 µs per element |
| Net fitted to the layout | 5 s for each net that is measured |

The computing time decides how fine the lattice is, because the border between solid and air needs most of the leaves. The lattice is bisected as long as a border of the area of a cube of the same volume, two leaves thick, fits the forecast of leaves for the sharp phase. On a bracket of 181 × 181 × 62 mm this gives the following sizes.

| Computing time | Intervals on the longest side | Finest element | Elements in the sharp phase | Memory |
|---|---|---|---|---|
| 1 to 3 min | 128 | 1.4 mm | 45 000 to 100 000 | 1 to 2 GB |
| 10 min | 256 | 0.7 mm | up to 590 000 | 5 GB |
| 30 min | 512 | 0.35 mm | up to 2.2 million | 24 GB |

| Decision | Rule |
|---|---|
| Which leaves split | Those at the border between solid and air, that is an intermediate density or a jump to a neighbour, and those inside solid with a steep energy gradient. |
| Which leaves merge | Uniform air down to one level below the initial mesh, and solid with little change in energy. |
| Deepest level of the layout | One level beyond the initial mesh, or two if half of the layout's time suffices. The density is still blurred there, so finer leaves would fill whole regions. |
| Deepest level of the sharp phase | The finest level at which the whole border fits the forecast. A border resolved evenly has no steps between fine and coarse patches. |
| When a level is given up | Only if the minimum number of steps no longer fits. One solve with many rounds does not discard the refinement. |

A free volume has one design variable per leaf. A section, a sector or a print keeps one per lattice cell, because its constraints relate single cells. Its mesh therefore follows other rules.

| Constrained study | Rule |
|---|---|
| Prescribed cells | Stay leaves of their own. Supports hang on them, and a leaf that averages them with free cells hides the layout there. |
| Border | Splits leaf by leaf in the order of importance within the forecast, because no variable lives on a leaf. |
| Steps | At least 120, even beyond the computing time. A load path moves by about one cell per step, and a design cut short ends as a weaker layout. |

### Density steps

| Quantity | Mapping |
|---|---|
| Length | The longest side of the stock box represents 200 mm. The Helmholtz radius is 16 mm at that scale unless the study gives a feature size. |
| Smallest feature | In a free volume at least five elements of the finest mesh and at most 15 percent of the longest side. A smaller request is raised, and the panel says to what. |
| Attachments | Transfer the loads and fixtures to their sampled Faces. A plate behind each loaded Face spreads the load. A flat fixture on the outer wall is optional, so the design chooses where it attaches. A recess or a bore stays whole. |
| Symmetry | Tie density variables across the orbit. Analyze the complete geometry with the actual loads. |
| Time | The density steps of a study that gets a smooth net take three quarters of the budget. The fit of the net gets the rest and can run beyond it. |

A scalar Helmholtz solve smooths the variables. In a free volume the filter continues into air beyond an open wall of the stock, so a solid has half its density there. A filter that ends at the wall would mirror the member and admit skins of half the feature size along the walls, which no net can follow. A normalized hyperbolic tangent maps the filtered density to a material fraction at the threshold that preserves the volume. The stiffness multiplier is 10⁻⁶ + (1 − 10⁻⁶)ρᵖ. An optimality criteria update limits each move and solves for a common volume multiplier.

| State | Operation |
|---|---|
| Coarse layout | Increase the exponent to three. Leave the phase after six small work changes at cubic stiffness or after two fifths of the density budget. |
| Sharpening | Raise the projection slope from one to sixteen, shorten the moves and tighten the equilibrium residual. |
| Mesh adaptation | Every ten coarse or seven sharp steps. Balance the tree and transfer density by volume. |
| End of layout | Filter the updated variables once more at full sharpness. Use the resulting nodal values and threshold for the volume surface. |

With N lattice cells, L leaves and K nonzero nodal couplings, the field arrays occupy O(N) space and the hierarchy O(L + K) plus the small dense root. A repeated run gives the same design. A checkpoint stores the chosen net, history and solved motion so reopening a part does not depend on repeating that search.

### Watching a run

The panel lists how many elements there are of each size. A section through the design space, normal to the shortest, middle or longest side, shows them as tiles in the colours of that list. Elements with material are opaque and empty ones faint. A changed section applies from the next iteration on.

### Constrained material groups

An extrusion ties its entire column together. On a polar grid all copies share a density. Print projection pools unsupported densities along the active support directions. The derivative follows the same pooled variables.

The midpoint of the two density phases separates solid from air. Only a shared element side counts as a connection. When a constrained field separates at the final cut, a gap search minimizes the material needed to reconnect the components. Ties use path length and then cell index. A component and its path receive a common volume-weighted density. Reapply the support constraints and the volume projection after each merge. With N samples at most N − 1 merges are possible. A component flood costs O(N) and a priority search costs O(N log N) with linear storage.

## Searching for an allowable mass

With a response limit and a binding mass cap, the solver first establishes load paths at that cap. Without a binding cap it starts midway between the mandatory and available masses. It orders the groups by the resulting field and brackets the lightest admissible finished solid.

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

The bracket follows the same ordering of the projected density field. A change in the topology of an opening can change stress discontinuously. The subsequent local search uses the energy distribution of the current incumbent. Rejected trials cannot replace it. The selected Body undergoes a final verification before its equilibrium is saved.

## Result and verification

The feature stores editable subdivision control geometry. The search grid describes material samples. A control point can extend outside the design space because the final trim applies to the limit surface. Rebuilding an edited cage applies the same stock and material cuts before measuring the result.

### Free volumes

The result of a free volume is a smooth subdivision net. The fit aims at an even curvature without any imprint of the elements, not at the fewest control points. All lengths of this stage are proportional to the feature size, up to the default one.

**Distance field.** The solver samples the filtered field on a padded grid with 64 or 96 intervals along the reference length and restores signed distances. Floating fragments go and enclosed pockets and narrow gaps close. Material continues through every support and load, on the outer walls as well as behind a recess or a bore, so that the final trim cuts exact Faces. The layout is then rounded by diffusion at three radii: three quarters, three eighths and three sixteenths of the feature size. A slender member rounds only in proportion to its thickness and keeps its core. After each lap a shift restores the volume.

| Layout | Treatment |
|---|---|
| One piece after the least rounding | Use the continuous contour. |
| In pieces | Read skins at the walls themselves and thicken all members by up to three samples until the pieces join, then take the volume back from the stout ones. |
| Still in pieces | Use the connected cells of the sharp design. |

**Starting net.** The occupied boxes of a coarse grid with twenty intervals along the longest side give a closed quad net of the same topology. A web thinner than a box counts as filling three quarters of one, so that none is lost.

**Fit.** The net is wrapped onto the contour, fitted, divided once and settled. Each step moves samples of the limit surface along their normals and penalizes uneven spacing within the surface. The penalty falls over the steps. The normal part of the differences has a small constant weight. A larger one would press the staircase of the starting net into the shape, none at all would let a thin web ripple between the samples. Quads that fold in a notch relax towards their neighbours, and the relaxed patch grows by up to three rings while the fold persists.

| Outcome | Next step |
|---|---|
| The net deviates by more than an eighth of the feature size or folds | Start again with a fifth more intervals. |
| No density gives a net at this radius | Take the next smaller radius. |
| No radius gives such a net | Measure the three closest ones. The measured solid decides. |
| A net passes the trim, the contacts and all limits | Stop if its compliance is within the allowed loss of the layout. Otherwise compare the next smaller radius. |
| Several nets passed | Take the smoothest within the allowed loss of the stiffest. |
| None passed in a free volume | Both sides of a film may have met. Thicken the layout by one sample, at most three times, and start again with the largest radius. After that, fail. There is no fallback to a shape of single cells. |
| None passed in a print | Use the height field of the design, see below. |

The volume of the net is corrected along its normals on the measured, trimmed Body, at most six times per net.

A correction moves controls and keeps the faces and tags of the net. The weights that give the samples of the limit surface from the controls are therefore made once per net, and so are the sums that give its volume. The linear solve of each step of the fit runs on up to four threads and has the bits of a solve on one.

### Smooth prints

A print on a Cartesian grid first gets the same smooth net, unless a mirror plane lies across the build direction. Its layout is a set of supported cells, and rounding it would bend a wall at the limit angle beyond that angle. Therefore every rounded layout is made to support itself before the fit.

**Support.** The solver passes through the distance field from the top layer to the bed. Each sample gets at least the distance of the sample above it, less the pitch times the sine of an angle. Below a face that leans out by exactly this angle the distance falls by just that amount, so such a face stays, and a flatter one gets material below it. The sine is half of the admissible one, because a net bends some degrees beyond its target where a member widens. The net passes the plane of the bed by two of its intervals, so that its walls stand upright there and the trim cuts a flat base with sharp edges.

**Check.** The overhang is checked on every patch of the finished solid, except for pieces of the net below the bed, which the trim removes. A net that fails gets a successor with more intervals and then a smaller radius.

| Print | Solid |
|---|---|
| A net passes the overhang check and all limits | The net. |
| No net passes, for example because the roof of an opening is round | The height field of the cells, if every column of material is free of gaps. |
| There is no height field either, or it fails the check | Repeat the density steps with the next stricter support relation and start again with a net. The stepped surface of the cells is never a result. The run then takes longer than requested. |

#### Resolving a constrained trim

A study with a response limit measures many trial solids, and a full or prescribed blank needs no layout. The constrained reconstruction uses the sharp field on the actual design intervals to retain these sites. It also supplies the measured trials for a response bracket. The following rules apply to that construction.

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
| Full blank, swept section, polar grid or a print without a smooth net | Use the corresponding constrained construction below. |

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

A wall of the height field on an end plane of the stock may belong to a kept Face on a part of its height only. The stock plane then supplies the whole wall. A height field that runs along the normal of a mirror plane is preferred, since its two sheets are images of each other. A print has its height along the build direction, and the rows of its controls lie symmetrically about a mirror plane that contains this direction.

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
