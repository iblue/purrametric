# Topology optimization

The [Optimize Topology feature](features.md) keeps the source solid and creates a second Body. The objective is to minimize compliance, the work of the applied loads on the solved displacement. A single equilibrium includes every load. A lower compliance means a stiffer structure for that combination of loads. With a mass limit alone the search maximizes stiffness at the requested allowance. Adding a stress or displacement limit makes the allowance a search variable. Among the feasible Bodies it has tested, the solver chooses the lightest and breaks a mass tie by stiffness. Any explicit mass limit still applies. The discrete search cannot certify a global optimum.

## Editing a study

Choose the source Body, material parameters and resolution. A printed orthotropic material uses the build direction for Z and a print path for X. Its elastic constants belong to these material axes. The build direction in a manufacturing constraint is a separate choice. The sample values in the material selector need to be replaced with measurements for the material and process.

Required and excluded regions can each use several Bodies or an offset from selected Faces. A Face offset measures distance from the trimmed region, including its rim. Only the part inside the source participates. A required site cannot also be excluded. Fixed supports and loads use Faces on the source. Normal force requires a plane. Pressure acts inward along the surface normal for a positive value. A torque distributes a couple about the loaded centroid with zero resultant force. The direction of a circle uses its axis.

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

## Continuation and connectivity

Cubic splines describe the continuous material field. The finite element model uses trilinear solid elements. A graded element scales stiffness with the cube of its material fraction plus a residual stiffness near void. The gradient of each design move comes from the solved strain energy and the integrated spline basis. Density projections return the corresponding derivative to all contributors. The following decisions use the current displacement space and the current mass allowance.

| Observation | Next action |
|---|---|
| Initial full design | Take a small first reduction if less mass is required. |
| New mass level | Hold the allowance to obtain comparable equilibria. Require two successive small changes while the mesh is growing. |
| Large change in compliance or integrated material transfer | Continue redistributing material at constant allowance. |
| Both changes small | Reduce the remaining mass in proportion to the observed settling speed. A step takes at most five percent of the present allowance. Stop reducing at the requested bound. |
| Disconnected material | Release displacement nodes in the cells along the separation and the first layer of the gap. Couple a free component to a route through the gap. A detached prescribed region requires a solid bridge. Rebalance the field and check connectivity before solving. |
| Final allowance | Refine the control lattice, increase projection sharpness and monitor consecutive changes in both work and material. |
| Stable sharp field | Evaluate connected solid candidates with the void elements removed. Backtrack the exchange size when compliance stops improving. |
| Search budget exhausted without settling | Report a convergence failure. The setup remains editable. |

The intermediate contour is the midpoint of the two density phases. Only a shared element side counts as a connection. A gap search minimizes the volume needed to reach the contour, then the number of cells, then the cell index. A component and its path receive a common volume-weighted value. The next equilibrium can increase or decrease both together. This operation preserves the unsharpened volume and the subsequent scalar balance restores the mass of the sharpened field. When a prescribed region is disconnected, only the missing route is tied to the prescribed density for that equilibrium. The solver searches for bridges again on the next step. The binary design must be a single connected solid.

Local equilibrium corrections act at independent fine nodes. Fixed nodes and nodes already represented by a coarse vertex remain in the base solve. The combined operator includes both directions of the coupling between the coarse shape functions and the independent nodal motions. New local degrees of freedom start at zero correction, which preserves the last displacement as the starting estimate. Residual refinement can also subdivide intervals in the background grid.

For a grid of N cells, a component flood takes linear time and memory. When components separate, a priority queue visits at most N sites per component in O(N log N) time with linear reusable storage. Fields and the element operator use storage proportional to the active grid and the number of distinct element templates. The elapsed time estimate changes with redistribution speed, refinement, the linear solve and the cost of constructing the Body.

## Searching for an allowable mass

When a response limit is present, the solver reduces the allowance towards the mass of the mandatory regions. It stops that reduction at an active mechanical limit or when the load paths leave no room for removal. A sharp design is then fitted and analysed. Its mass comes from the resulting volume. Its displacement and stress come from integrating the actual Body, including the stock and material tools.

| Trial outcome | Next action |
|---|---|
| All limits satisfied | Keep the better measured result and try a smaller allowance. |
| Mass exceeds the cap | Lower the upper bound. |
| Stress or displacement exceeds a limit | Raise the lower bound. Refine the linear solve first if a value falls within one relative solver residual of its limit. |
| No buildable surface or verified equilibrium for this trial | Keep the last feasible Body and try more material when a larger allowance is available. |
| No distinct projection between bounds | Test the inclusive upper endpoint if needed. Start local removals from the best verified Body. |
| Removal improves measured mass and satisfies all limits | Keep it and grow the next step up to the exchange allowance. |
| Removal fails to improve the result | Halve the step down to the lightest free group. Stop if no distinct lighter proposal remains. |

The bracket follows the same ordering of the spline field. A change in the topology of an opening can change stress discontinuously. The subsequent local search uses the energy distribution of the current incumbent. Rejected trials cannot replace it. The selected Body undergoes a final verification before its equilibrium is saved.

## Result and verification

The feature stores subdivision control geometry. A section can use a swept cage. A varying thickness can use a second editable control net intersected with the profile. A general solid uses a surface cage. Sharp boundaries and retained analytical Faces participate in the boundary representation. A local turn at a rim can have disjoint layer samples in neighboring columns. The fit accepts that turn when the material returns through an adjacent row or the free gap lies within the support of the cubic basis. A separate pair of sheets can follow each resolved internal split. The fit checks the actual intersections, including mask cuts. On uniform grids the solver can move free sheet endpoints inward by up to half a layer to correct excess mass before removing more cells. Protected columns keep their heights.

For a kept cylindrical bore with two complete circular ends and transverse openings, the kernel can build the annular wall between the ends and recut the crossing holes with the source. This preserves the circular wall around the openings. The construction is restricted to studies without competing exclusions. Other Face tools follow the trimmed Face.

Subdivision surfaces can require many Faces around extraordinary vertices and complex branches.

The measured volume of the reconstructed Body determines its mass. Excess mass triggers a correction and a new measurement. The final equilibrium integrates the occupied portion of each element against the finished boundary. The stress and displacement displays use that solution. These are linear elastic estimates. Peak stress can be sensitive to load idealization, fixture corners, sampling and the resolution of thin members. A single equivalent stress and tensile strength do not predict every failure mode of an anisotropic print. Check engineering decisions independently.
