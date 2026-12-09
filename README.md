# purrametric

purrametric is a parametric B-rep CAD kernel with its own user interface in the browser. The goal is a kernel at the level of commercial kernels: features with history and stable names for the topology (topological naming), exact geometry, a consistent tolerance model and the same results on every platform, native as well as in WebAssembly.

The kernel is written in Rust (`kernel/`), the UI in TypeScript with React (`app/`).

## Status

The first end-to-end path is implemented:

- **Sketch:** points, lines, circles, arcs and ellipses in a plane, every sketch with its origin as a fixed point, geometric and dimensional constraints, a deterministic solver, trim, split, extend and sketch fillet, regions and profiles. In the kernel a sketch can also be spatial (points, lines, arcs and splines in space); its feature and UI are being built ([doc/space-curves.md](doc/space-curves.md)).
- **Surface Sketch, Split Line, Extrude on faces:** a Surface Sketch lies on faces that are not planar, joined along smooth edges: they are laid flat from the point the user clicks (cylinders, cones and every face that unrolls like them with true lengths; a torus in closed form with true lengths along its meridians; every other face of double curvature stretched as little as possible), and the user draws on them wrapped or unwrapped with the tools of the planar sketch, on every turn around a band. Its regions are the pieces into which the images of its curves cut its faces. Split Line splits the faces of a Surface Sketch along its curves into these pieces; the new edges are named after the curves they come from. Extrude takes regions of a Surface Sketch along the normals of their faces by a depth, the way the faces face or into the material, by the construction of Thicken: added it raises them (emboss), removed it sinks them (deboss), also as a new body or intersected. Rule and cases: [doc/surface-sketch.md](doc/surface-sketch.md).
- **Extrude:** extrude regions of a sketch to a new body or unite them with the bodies of a scope (`Add`), subtract them from those bodies (`Remove`) or intersect them with those bodies (`Intersect`), with a preview while the parameters change. The extrude starts in the plane of the sketch or in a parallel plane at the distance of the offset (From: Offset), from which every length and every end is measured. Every side of a solid can have a draft (outward or inward): lines become inclined planes, arcs and circles become cones, corners stay corners. An end at an object (vertex, face, next body, body) can lie an offset in front of or behind it: the object is moved along the side. Instead of along the normal of the sketch, the extrude can go along the direction of an edge, a line, a face or a plane, oblique to the sketch; every length is then measured along this direction. Principle and cases: [doc/extrude-start-draft.md](doc/extrude-start-draft.md).
- **Surfaces:** extrude, revolve, sweep and loft optionally build sheet bodies with the same feature: the list "Solid/Surface" on the page of the feature chooses whether the areas of the regions become solids or the contours of the profile become sheets. The tab "Surfaces" of the Command Toolbar lists the features that work with sheets (plus sketch and plane); a feature started there builds sheets and shows its preview fully instead of as a ghost, on "Features" it builds solids. As a surface, the profile takes regions (their boundary contours, without caps) and curves of a sketch that connect at shared end points into open or closed chains; every connected piece is a sheet body of its own. The side faces are named as for the solid (`Side(…)`), the boundary edges `StartEdge`, `EndEdge` and `SideEdge`. A profile of curves also sweeps a sheet within its own plane where the direction of a surface extrude (blind or symmetric) or a straight piece of the path lies in it: the sheet between the profile and its copy ([doc/sweep.md](doc/sweep.md), section 3a). A sheet ends at a length; ends that would have to trim it (Up To Next, Up To Body, inclined plane, curved surface) are rejected by the kernel with `EndTrimsSurface`. A solid, on the other hand, also ends at a sheet with Up To Next, Up To Body and Up To Face, as long as the sheet reaches across the whole profile. The loft takes one section per sketch from regions or from a chain of curves, and as a surface one section per chain of edges of bodies, in a plane or not (read over the plane it lies in or fits best; the edges stay as they are), all closed or all open; through open chains it runs from end to end, the side edges at the ends are boundary edges and appear in the preview as fixed connectors. Principle and case tables are in [doc/surface-features.md](doc/surface-features.md).
- **Delete Face, Delete Body:** Delete Face removes faces from their bodies; with the option "Delete" what remains of a body is a sheet (one per connected piece), under the names everything had; with "Delete and Patch" the faces around the hole grow on their surfaces until they close it, and the body keeps its kind (fillets and chamfers give their sharp edges back, holes and pockets close; rules, cases and limits: [doc/delete-and-patch.md](doc/delete-and-patch.md)). Delete Body removes whole bodies, solids or sheets.
- **Trim Surface:** trims surface bodies at bodies (surfaces or solids) or at a plane and keeps the pieces in front of or behind the tool; the tool stays. In the kernel this is the Boolean of a sheet with a sheet. Rule and cases: [doc/surface-features.md](doc/surface-features.md).
- **Extend Surface:** pushes boundary edges of surface bodies outward by a distance, measured along the surface; the face grows on its own surface, no new one is created. What adjoins at the ends of an edge continues on its curve, two selected edges meet in a mitre. Rule and cases: [doc/surface-features.md](doc/surface-features.md).
- **Planar Surface:** builds planar surfaces from curves that close in a plane: regions and curves of sketches and edges of bodies, also mixed. Chains inside each other give holes, chains next to each other one surface body each. Rule and cases: [doc/surface-features.md](doc/surface-features.md).
- **meowNURBS:** fills a closed boundary of edges of bodies and curves of sketches with the fairest NURBS surface as a new surface body; a curve of a sketch that other curves or point entities cut is picked piece by piece there, between the cuts ([doc/boundary-pieces.md](doc/boundary-pieces.md)), with a continuity G0 to G3 per piece of the boundary (set in the list of the page, or by a click on the tag with the continuity at the middle of the piece in the 3D view) and optional guide curves with a strength; the feature, its page, its file format and its error codes are in place, the solver is being ported. Principle and open points: [doc/meownurbs.md](doc/meownurbs.md).
- **SubD:** the tab "SubD" of the Command Toolbar models free-form shapes by pushing and pulling a control cage (quads, triangles and n-gons, with sharp and semi-sharp creases and corners). A feature `Subd` holds the cage; its mode edits it with a manipulator (World, View, Selection or Normal space, soft selection), loops, rings and the other selections, live mirror and radial symmetry, and 59 tools: primitives (box, plane, disc, cylinder, cone, sphere, quadball, torus), cages from curves and Edges (extrude, revolve, sweep with a rail, loft, pipe) and from four-sided Faces, topology (extrude, inset, insert loop, offset edges, insert point, slice, subdivide, bevel, bridge, fill hole, weld, stitch, unweld, delete, dissolve, collapse, spin edge, duplicate, detach, flip, mirror), shape (slide, smooth, flatten, straighten, circularize, set position, interpolate, pull onto Faces, match a boundary to a curve or Edge in G0 or G1, also associatively, thicken), creases, freeze, OBJ import and export, and a check. The cage becomes Bodies on exact NURBS: bicubic B-spline rectangles where the cage is regular and G1 caps of degree 5 around irregular vertices, so every other feature (Boolean, Fillet, Hollow, Knit, meowNURBS, Surface Sketch, STEP, Evaluate, …) works on them. Principle, tools, data structures and cases: [doc/subd.md](doc/subd.md); what the other features do with SubD Bodies: [doc/subd-interop.md](doc/subd-interop.md); it also lists the documented limits of the other features on SubD Bodies: a round whose band folds or for which no ball fits fails with `TooBig` (the rim of a bore under the cap of a corner from 1.15 mm), and Delete and Patch refuses a hole between Faces that meet at only a few degrees (across a cap cell) with `DoesNotClose`.
- **Knit:** joins surface bodies along their shared boundary edges into one surface body, or into a solid if they close. No face is created; faces that end up side by side on one surface become one. Rule and cases: [doc/surface-features.md](doc/surface-features.md).
- **Offset Surface:** copies surfaces at a distance along their normals as a new surface body with the same topology; where the offset surfaces meet, their edges lie. Rule and cases: [doc/surface-features.md](doc/surface-features.md).
- **Thicken:** turns a surface body into a solid of a thickness, in front, behind or on both sides: the body between two offset copies of the surfaces, closed at the boundary by side faces. Rule and cases: [doc/surface-features.md](doc/surface-features.md).
- **Coincident faces:** where faces of two bodies lie in the same place (the end of a cylinder on the sheet up to which it reaches), the viewer shows both bodies in stripes instead of the noise of the depth buffer; the stripes of the second are darker so that they can be seen even with the same material. Rule and cases: [doc/ui/overlapping-faces.md](doc/ui/overlapping-faces.md).
- **Revolve:** revolve regions of a sketch about an axis (a line of a sketch or a straight edge), to one side, symmetrically or in two directions, up to a full revolution; profiles of lines, circles and circular arcs give planes, cylinders, cones, spheres and tori (also lemon and apple shapes), profiles that touch the axis give poles and apexes. Ellipses and splines in the profile are rejected by the kernel with `Unsupported`, a profile that crosses the axis with `CrossesAxis`.
- **Sweep:** sweep regions of a sketch (for a surface also curves of a 2D or 3D sketch or edges of bodies) along a path of lines, arcs, ellipses and splines of one or more sketches; the path is a chain, open or closed, also across planes, and at corners between straight pieces the profile runs in a mitre. The profile is carried along rigidly, in the position relative to the path in which it is drawn, also oblique to or away from the path; the revolve also turns about an axis outside the plane of the profile. Revolve and sweep have the same results as extrude (new body, `Add`, `Remove`, `Intersect`). Rule and cases: [doc/sweep.md](doc/sweep.md).
- **Boolean:** union, difference and intersection of solids and sheets following the flow of the architecture (candidates, events, intersection curves, groups, imprinting, classifying, assembling), with coincident surfaces, cavities, several tools and touches in edges and points; what does not give a manifold (e.g. a wall of thickness 0) fails with `NotManifold`. A sheet as a tool trims a solid (the part in front of or behind the sheet stays), a solid trims a sheet; the union with a sheet and Booleans of two sheets are rejected by the kernel (`SheetOperands`). Intersections of surfaces in closed form: planes and ruled surfaces of the same direction, surfaces with a common axis (circles), oblique planes through cylinders and cones (ellipses, or parabolas and hyperbolas), planes through the axis of a torus, cones with a common apex and cylinders of equal size with crossing axes. All other pairs are marched: start points with a guarantee via normal cones, intersection curves (`IntersectionCurve`) with a joint fit of curve and PCurves as B-splines; if branches cross (e.g. the figure eight of a cylinder that touches the wall of another from the inside), every branch ends at the crossing point, and in its touch zone the curve follows the guide instead of the corrector. An Edge that lies on a surface over a part of its range only (a circle across the four Faces of the flat bottom of a SubD solid, each a NURBS patch) is a section on every Face it lies on, from the rim of the Face to its other rim, where it leaves it ([doc/curve-surface-parts.md](doc/curve-surface-parts.md)).
- **Boolean feature:** unite bodies, subtract them from each other (also with kept tools) or intersect them.
- **Mirror:** mirror bodies (solids and sheets) at a base plane, a planar face or a construction plane, as bodies of their own or united with their original; faces that lie on the same surface across the mirror plane merge. The faces of a mirror image are named `Copy` of their original, edges and vertices after the faces around them. The mirror image keeps the parametrization of every surface; surfaces of revolution get a left-handed frame and every face looks to the other side of its surface (`Facing`), planes, circles and ellipses stay right-handed. That no result depends on handedness is checked by counter-tests: every SSI test, every test of the Boolean and every test of the blend also runs with mirrored operands. Features are mirrored by regenerating them anew in the mirror image: their sketches lie mirrored, and what a feature specifies relative to the normal of the sketch or as a sense of rotation is reversed ([doc/pattern.md](doc/pattern.md), section 17).
- **Transform:** move or rotate bodies (solids and sheets), in place or as a copy: by a vector, along a direction by a distance, from one point to another or about an axis. A moved body keeps every name, later references find it at its new place; a copy is named `Copy` of its original like the image of a mirror and carries its looks and threads. Scaling is still missing. Rules and cases: [doc/transform.md](doc/transform.md).
- **Linear Pattern and Circular Pattern:** copy bodies (solids and sheets) along one or two directions or about an axis, every copy a body of its own; direction and axis from a base axis, an edge, a curve of a sketch, a face or a construction plane, equal spacing, a second arm (symmetric or its own), pattern seed only, instances to skip (markers at every instance in the preview, a click skips it or brings it back). The copy of a face is named `Copy` of its original with the instance `(i, j)` as a second source, independent of the count. Features are regenerated anew at every instance: the sketches they use move along; an object of an earlier seed feature (e.g. the edge a fillet rounds) is replaced by its copy; ends at faces, Through All and the scope are solved anew per instance. Features are picked on the page by a click in the feature tree. Rules and cases: [doc/pattern.md](doc/pattern.md).
- **Fillet:** round edges and the edges of selected faces with a constant radius per set, tangentially adjoining edges included. Straight and circular edges between surfaces that keep their shape along the edge (planes, cylinders, cones, spheres, tori from extrude, revolve, sweep and Booleans) become cylinders, tori or spheres; at the ends caps (the end face is shortened or grows), mitres of two blends and sphere corners of three blends of the same radius. What goes beyond that (other edges, run-outs, overflows, mixed corners, strips with holes or overlapping strips) fails with `Operation.Blend.Unsupported.<Reason>`.
- **Chamfer:** bevel edges and the edges of selected faces along a straight chord, per set with equal distances, two distances or distance and angle, and on the same blend operation as the fillet. A distance is the offset from the surface, not a length on it: at a right-angled edge the contact curve lies on the one surface at the distance of the other. "Swap sides" swaps the two distances; left and right apply along the chain that arises from the first edge of a set, seen from outside the material. A chamfer overflows only with a notch.
- **Hole:** holes at points of sketches, along the normal of their sketch: simple, with counterbore or countersink, blind with a drill point (118°) or through all, from the entry into the part (where the axis first enters a body of the scope) or from the sketch plane; many instances in one Boolean, their faces named by role (`Bore`, `Counterbore`, `Shoulder`, `Countersink`, `Entry`, `Tip`) and point. The page of the hole fills in the dimensions from presets of the standard holes of metric screws: tapped hole (ISO metric coarse thread with tap drill per ISO 2306), clearance hole (ISO 273, fine, medium, coarse), counterbore for socket head cap screws (ISO 4762, DIN 974-1) and for countersunk screws (ISO 10642, DIN 74 F), M1.6 to M24. A cosmetic thread (nominal diameter, pitch, full length or depth) is information, not geometry; the model views report every thread with the faces that carry it, and per hole its axis; the viewer shades the turns of the thread (a helix with its pitch) on these faces in the model and in the ghost, the page of the hole lists the faces in the preview.
- **Shell (Hollow):** turns solids into walls of a thickness, inside or outside, open at the selected faces or closed around a cavity. The walls are the difference of the body and its offset (every closed face offset by the thickness, every opened one in its place); the Boolean decides opening and rim. Where the offset would have to change its topology (rounds smaller than the thickness, regions thinner than two thicknesses, steps at tangent openings), the feature fails with the object that shows it. Rule and cases: [doc/hollow.md](doc/hollow.md).
- **Move Face:** moves faces of solids along their normals by a distance, out of the material or into it; the faces around them grow or are cut back to meet them, a step face joins a moved face to a tangent neighbour that stays, and every face keeps its name. A hole whose wall moves past its axis, a plate moved through itself and a face that runs into the solid elsewhere fail with the object that shows it. Rule and cases: [doc/move-face.md](doc/move-face.md), the rule shared with Draft and Dome: [doc/local-face-operations.md](doc/local-face-operations.md).
- **Part:** list of features with regeneration, rollback, suppress, undo and redo, stable names for faces, edges and vertices, save and open in our own file format, in the browser or as a file.
- **STEP export:** the command "Export STEP" in the title bar writes the solids of the part as a STEP file (AP214, millimeters) with the name of the part, every body with the name the UI shows. Planes, cylinders, cones, spheres, tori, lines, circles, ellipses and the NURBS of the kernel are exact in the file, the extrusion of a NURBS curve as the B-spline surface it is; blend, sweep and loft surfaces, the extrusion of a conic and curves on surfaces are approximated by the kernel as B-splines to 10⁻⁶ mm (fit of the geometric algorithms), every face is checked when written (its edges lie in the written patch, the gap between written edges and surfaces is measured), and the uncertainty of the file names the largest measured gap; a face that runs through one of its edges twice without its surface closing there (the twisted sweep of a ring, the torus of a SubD cage whose rings close with a shift) is no manifold face of the standard, and is written as the two faces its parameter rectangle falls into when cut along a line of the direction in which its surface closes, through the middle of the stretch across it that no loop reaches into, each on its half of the surface, with the edge of the line as one edge more (read back as two faces, an edge and a vertex more); one that cannot be cut so is rejected. The kernel's own reader reads the file back; sheets are not written, colors neither.
- **Geometry:** plane, cylinder, cone, sphere, torus, extrusion surface and NURBS surface; line, circle, ellipse and NURBS curve (rational, open or periodic). So far NURBS arise only as fits of intersection curves and PCurves, not yet from any feature.
- **UI:** Command Toolbar (tabs of panels: the few promoted commands of a group as buttons, a menu of all of them under the name of the panel, the command last run from a menu first, and a search of commands by the key S; no tab scrolls from 1280 px width, see [doc/ui/command-toolbar.md](doc/ui/command-toolbar.md)), feature tree, Feature Settings, sketcher, SubD mode (a cage of quads edited with tools and a manipulator, finished into a solid Body; see [doc/subd.md](doc/subd.md)), 3D view in WebGL 2, English and German.
  - Parts as documents: the name of the part is in the title bar and at the root of the feature tree; a click on it renames the part. "Save" (Ctrl+S) stores the part under its name in the browser (IndexedDB), an unnamed part first gets a name (suggested "Part 1", "Part 2", …); if another part of the same name is already there, the app asks whether it is replaced. "Open…" (Ctrl+O) shows the saved parts, the most recently saved first, opens or removes one or opens a file; a part from a file is named like the file. "Download" saves the part as `<Name>.purr`. A renamed saved part is renamed in the browser too. Name and save state are in the autosave together with the content in one write, so that a reload never attaches a name to someone else's content.
  - Origin (in the model and in the open sketch, can be shown and hidden in the HUD) and an X/Y/Z triad at the bottom left.
  - The space bar or the button in the HUD shows the view selector around the model: a transparent cube with cut-off edges and corners whose 26 faces choose the standard views (the six sides Front, Back, Left, Right, Top and Bottom, the twelve views between two sides and the eight isometrics). The cube has its own perspective, and sides that are seen from inside stand offset outward next to it, so that every face can be reached from every viewing direction; Alt reaches through the front face to the one behind it. The face under the pointer lights up and names its view, a click turns the model there. The middle mouse button rotates cube and model together. Space bar, Escape, a click beside the faces or outside the view close it; the camera then returns if it was not moved. In input fields the space bar stays a normal text input.
  - A feature consumes the sketches of its input: extrude and revolve the sketches of their regions, sweep those of profile and path, loft those of its sections and guides, hole those of its points; a sketch consumes the construction plane on which it lies. The feature tree shows what is consumed collapsed in the first feature that consumes it (`consumedBy`). On consuming, the kernel hides the sketch or plane, in the same step of the history; if after a change no feature consumes it any more, e.g. because it was deleted, it shows it again. Via the context menu a consumed sketch can be shown again to keep working with it. While a feature is being edited, preview and input show its consumed sketches and planes even if they are hidden. The rollback bar lies between the features of the top level; placed before a feature, it also rolls back what that feature consumes.
  - Hover connects 3D view and feature tree: an object under the pointer also lights up in the tree (the features that created it, and its body), a row in the tree lights up its faces or the curves and regions of its sketch. A right-click on a base plane or a planar face offers a sketch on it.
  - The page of a feature with a result offers the preview modes "None", "Ghost" and "Full" (`None`, `Ghost`, `Full`) during editing, the page of a sketch does not. The default is "Ghost": the model stays as it was before the feature, and only the new surfaces lie over it as a non-selectable ghost, for a fillet thus the blends, not the trimmed faces; what lies inside the material (a pocket) is visible too. "Full" shows the proposed part, "None" sends no preview requests and discards waiting requests locally. What the selection fields hold is shown as selected and clickable in all modes, even if the shown result no longer contains it (e.g. a filleted edge). Mouseover on entries of the selection fields highlights their source geometry even when hidden or after consumption by the feature, including regions of hidden sketches. The preview setting belongs only to the open draft.
  - In the sketcher, points snap to the origin; Coincident, Midpoint and Concentric connect objects (e.g. a circle center with the origin; Midpoint puts a point where a line, an arc or a curve taken from the model, e.g. an edge on a NURBS curve, halves its length), Symmetric makes two points mirror images about a line, Collinear puts lines on a common straight line.
  - Vertices and edges of the model and points and curves of earlier sketches can be snapped to, dimensioned and named in relations in the sketch; the end of a curve of an earlier sketch, also of a spline, is a point with which e.g. the center of a profile coincides. Pierce places a point where an edge or a curve of an earlier sketch pierces the plane. Rule and cases: [doc/sketch-outside.md](doc/sketch-outside.md).
  - Polygon draws a regular polygon from center and corner with the number of sides on the page of the tool (3 to 100); its corners lie on a construction circle, its sides are of equal length.
  - Del also deletes points: drawn points and fit points of a spline, which keeps running through the others. A point that another entity needs (e.g. the end of a line) goes only with it.
  - A click places text; then you type, and the kernel shows the text while you do. The app ships fonts (Open Sans, Roboto Slab, Noto Serif, Droid Sans Mono), your own TrueType files can be loaded (see [doc/sketch-text.md](doc/sketch-text.md)); a double-click on a text changes it.
  - Split splits a line or an arc at the clicked place (also at an intersection point or in the middle), at a point everything it lies on. Extend lengthens the end closest to the first click up to the curve of the second click, also up to an edge of the model; the kernel shows the extension as a preview.
  - Sketch Fillet rounds the clicked corner where two lines end by an arc of the radius on the page of the tool, tangent to both; the lines end at the arc, the corner stays as a point on both lines, and the kernel shows the arc at the corner under the pointer as a preview. Rule and cases: [doc/space-curves.md](doc/space-curves.md).
  - Tangent and Perpendicular take a spline through points at its end that lies on the other curve (a line, a circle or an arc, a spline, an edge of the model of any shape; Perpendicular a line or a spline through points): the kernel shows the handle of that end, relates its leg, the line from the end to the handle, and keeps the end on the curve, e.g. a spline that leaves a vertex of the model along the edge through it, or one that ends somewhere on an edge and stays tangent to it as its end is dragged along the edge. A line or an arc is tangent to a curve taken from the model at any point of it that is held on that curve. Rule and cases: [doc/space-curves.md](doc/space-curves.md).
  - Bridge joins the ends of two curves (in the planar and the 3D sketch) by a spline by control points that continues both with the continuity (G0 to G3) and the tension of each end set on the page of the tool: a click near an end of a curve picks it, the second click makes the bridge, which the kernel previews to the end under the pointer. Rule and cases: [doc/space-curves.md](doc/space-curves.md).
  - Smart Dimension (key D): pick one or two objects; the kernel offers the possible dimensions, the pointer chooses horizontal, vertical or aligned, or the angle sector; a click places the dimension, the editor takes expressions with units (`2*(10+5)`, `1in`, `90-30deg`).
  - Labels of dimensions and whole entities can be dragged (a line moves, a circle or arc changes its radius).
- **Development:** Vite swaps a changed component without reloading (React Fast Refresh). If the page does reload (store, viewer, a new kernel, F5), it continues where it was: camera, shown planes and origin, tabs, an open sketch, an open feature page with its draft and the selection; the part comes from the autosave. If the kernel restarts, the app opens the part again and restores sketch, page and selection the same way. For this the UI holds the names itself (its nodes), the new session gives them their numbers (`Resync`).
- **Mass properties:** in the tab `Evaluate` the tool measures surface area and, for solids, volume, mass, center of mass, principal moments and principal axes as well as moments and products of inertia at the center of mass and at the world origin. Without a selection all bodies are measured; selected faces, edges and vertices determine their bodies. The shared density is entered in g/cm³, results are shown in mm, g and g·mm². Sheets contribute only to the surface area; overlapping bodies count individually.
- **Evaluate:** in the tab `Evaluate`, next to the mass properties, are the tools for checking shape and appearance; the kernel computes the geometry, the UI shows it. The settings of the tools survive a reload.
  - **Measure:** one or two selected faces, edges or vertices: kind, area or length, radius, center, axis, normal or direction, point; for two, the smallest distance with foot points and components, certified by a branch-and-bound search (where the nearest points form a curve or surface, it reports the proven lower bound), plus angle, normal distance of parallel planes and distance of centers or axes. The segment is labeled in the view.
  - **Section view:** the model cut open at a base plane with an offset, the section area of the solids filled as a cap; what is cut away cannot be selected. The section stays until it is switched off.
  - **Zebra stripes, draft, curvature:** color the faces, one analysis at a time, also while a feature page is open: reflection of stripes or isophotes towards a light; draft against a pull direction (axis, reversed, or the direction of a selected plane, planar face or straight edge); Gaussian, mean, maximum, minimum curvature or minimum radius at the points of the shown meshes, over the automatic range of the kernel (5th to 95th percentile by area) or a fixed one, with principal curvatures and directions under the pointer.
  - **Curvature comb:** teeth along selected edges, sketch curves and isolines of faces, the envelope through their tips and the smallest radius labeled.
  - **Continuity:** G0 to G3 at the smooth edges of the model or at selected edges, judged against tolerances (G3 analytically from third derivatives); the edges colored in the view by their state, on request with the deviations plotted, and as a sortable table that can be copied.
  - **Material and light:** looks from a library (print, metal, machined metal, plastic, glass, other) for the part, features or faces, with color, roughness and the settings of the look (layer height and build direction, axis, tool diameter, texture size); the view shows them before they are applied. The part stores them (a step of the history, in the file), faces via their names, so that a look survives regeneration. Appearance only, no physical material. The light of the view is also set there (brightness, direction and strength of the main light, studio, shadows, ambient occlusion); in the menu of the display modes "Material rendering" switches the materials off and on as soon as a look is set. Both survive a reload.
  - The shaders of the viewer are compiled in the background (`KHR_parallel_shader_compile`, without the extension deferred by one frame); until a program is ready, the view draws a simpler version.
- **X-Ray:** in the tab `Evaluate` a click on a face, edge or vertex shows what the kernel holds about it: name, geometry with parameters, topology and the tessellation (points, triangles, quality), plus in the 3D view the triangles with their sides and points, or the sampling of an edge.
- **Debugger:** a tab `Debug` with which you stop the native kernel from the browser under gdb, step through the Rust code, look at variables with their types (also by mouseover in the source) and draw geometry from variables in the 3D view.
- **Docs:** the command `Docs` in the tab `Debug` opens the built documentation of the kernel in a new tab: one page per function with parameters, example, callers and walkthrough. `npm run docs` in `app/` builds it into `kernel/target/walkthroughs` (from scratch about three minutes, without a change about ten seconds, needs `rust-analyzer`); from there the development server serves it, without a build it answers with 404. `index.html` also opens without a server from the file system.
- **Part tests:** parts with expectations in `kernel/parts`, ordered by feature, those that build and those that fail for good reason. Every test checks validity, that the trace does not change the result (off and full), counts, volume, area and center of mass, and compares itself with its approved snapshot, everything measured within a tolerance. In the tab `Debug` the command Part Tests shows all tests with verdict and runtime, opens the part of a test, approves changed tests and creates a new test from the open part with "Save as test" (the runner suggests the expectations from the result). `kernel/parts/perf` contains large parts (e.g. 900 holes in a plate) for runtime.

- **Bug reports:** the button "Report a bug" in the title bar (Ctrl+Shift+B) saves at any time the part, what is being attempted right now (the open sketch in its current state or the draft of the open feature page), a note and the last requests and messages in `bug-reports/<timestamp>/` (ignored by git), plus the reproduction file of a bug of the native kernel.

Not yet implemented are, among other things, variable radii and fillets with procedural surfaces.

## Layout

```text
kernel/                 Rust workspace, one crate per layer (kernel/crates/<name>, package pm-<name>)
  layers.toml           allowed dependencies between the crates, checked by a test
  lints/                the kernel's own lints for Dylint (float_comparison), with their own nightly toolchain
  parts/                part tests: <name>.part.json, <name>.test.toml (expectations), <name>.snap.json (snapshot)
app/                    npm workspace of the UI
  packages/ui           React: frame, panels, modes (sketch, SubD), features, sketcher, debug tab
  packages/store        state of the app and the flows between UI and kernel, state of the debugger
  packages/viewer       3D view in WebGL 2, without React
  packages/kernel-client queue and transports to the kernel, DAP client of the debugger
  packages/protocol     types of the messages generated from Rust, and their envelope
  apps/web              the web app that puts everything together; server/ contains the debug bridge, the part tests and the docs for Vite
  e2e                   end-to-end tests with Playwright
doc/writing-docs.md   how the code is documented (English)
doc/ui                  documentation of the UI (English), e.g. the Command Toolbar and the rules for the icons
tools/walkthroughs      builds the documentation of the kernel from code, catalogs and recordings
tools/float_comparisons.py counts the messages of the lint float_comparison per crate
tools/kernel_tests.sh   runs the kernel's tests and the examples of its doc comments side by side
tools/gate.sh           runs the slow steps of the gate side by side (kernel tests, lints over WebAssembly, e2e)
```

The layers of the kernel from top to bottom: `features`, `exchange` (reading and writing STEP), `operations`, `analysis`, `face-algorithms`, `oriented-geometry`, `topology`, `sketch`, `subd` (the control cage of a SubD, its operations and its surface), `font` (TrueType fonts for texts in the sketch), `geometric-algorithms`, `geometry`, `arena`, `errors`, `naming`, `numerics`, `cache`, `trace`. Above them are `protocol` (the messages to the UI), `api` (session and mapping onto the protocol), the transports `wasm` and `server` and the tests `testing` (part tests and library).

The kernel runs either as WebAssembly in a web worker or natively behind a local HTTP server (`pm-server`). The UI speaks the same protocol with both.

## Prerequisites

- **Rust** via [rustup](https://rustup.rs). `rust-toolchain.toml` fixes the version; rustup installs it together with Clippy, rustfmt and the target `wasm32-unknown-unknown` on the first call of `cargo`.
- **Node** 26.12.1 (`.tool-versions`) with **npm** 12.2.1 (`packageManager` in `app/package.json`).
- **gdb** version 14 or later (with support for the Debug Adapter Protocol), for the debug tab and for the test of the kernel's pretty printers (in the kernel's test run).
- **Python 3** for `npm run docs` and `tools/float_comparisons.py`.
- **cargo-nextest** for the kernel's test run: `cargo install cargo-nextest@0.9.146 --locked`.
- **Dylint** for the kernel's own lints: `cargo install cargo-dylint@6.3.1 dylint-link@6.3.1 --locked`. rustup installs the toolchain of the lints (`kernel/lints/*/rust-toolchain.toml`, nightly) on the first call.
- **hf** 2.3.0, the command-line tool of Hugging Face from the Python package `huggingface_hub` (`pip install huggingface_hub==2.3.0`), only for downloading the library (`pm-testing library fetch`).

Install the dependencies of the UI once:

```sh
cd app
npm ci
```

## Starting

All commands in the directory `app/`.

**With the kernel as WebAssembly** (as in the finished product):

```sh
npm run dev
```

This builds the kernel into `apps/web/public/kernel/pm_wasm.wasm` and starts Vite. The app then runs at the address Vite prints (usually http://localhost:5173).

**With the native kernel**, e.g. to watch it in the terminal:

```sh
npm run dev:native
```

This starts `pm-server` (port 7001) and Vite together; the pages of this Vite talk to the native kernel without further ado. A page can also choose the kernel itself: `?kernel=worker` takes the WebAssembly kernel, `?kernel=http` the native one. Port 7001 must be free; otherwise the kernel exits with a message, and the development server aborts with it, also under `--debug`. The server logs every request in the terminal. If the boundary of a feature catches a bug of the kernel, it writes a reproduction file to `/tmp/purrametric-bugs` instead of ending the session.

**With the debugger:**

```sh
npm run dev:native -- --debug
```

This builds the kernel without optimization (Cargo profile `debugging`) and lets Vite start the `pm-server` under gdb. In the app the tab `Debug` shows the kernel: at first it runs. To stop it, you open a file via the path field below the 3D view (relative to `kernel/`, e.g. `crates/api/src/session.rs`, Enter), click on a line number to set a breakpoint, and trigger an action in the app that executes this line; the first line of `Session::handle` in this file runs on every request. Then there are Continue (F5), Pause (F6), Step Over (F10), Step Into (F11), Step Out (Shift+F11), call stack and variables. Pause (F6) stops the kernel where it is waiting right now.

Breakpoints survive a reload of the page and a restart of the development server: the debug bridge stores them in `app/apps/web/.debug/breakpoints.json` (ignored by git) and sets them at startup, before the kernel runs. While the kernel runs after a step, the last stop stays in the left column (dimmed) until the next one has finished loading; expanded variables stay expanded across stops as long as their names lead to them.

The debug tab has an inspector, also without a running debugger: for the selected face, edge or vertex of the model it shows what the kernel knows about it (IDs, name, geometry with its data, loops and lanes, tolerances), and the 3D view shows the object with its tessellation (the triangles of a face, the points of an edge).

gdb shows common types of the kernel readably even before expanding them, with pretty printers that the debug server embeds in its binary (`kernel/crates/server/gdb/printers.py`): a name as its text (formatted by the kernel, as in the log), an arena as the number of its objects and the objects by ID (`VertexId(3) = …`), a `PersistentMap` as its entries, an ID as `FaceId(3)` and `Vec2`/`Vec3` as coordinates.

Variables of the types the kernel can draw (vector, Curve, PCurve, Surface, World, State, the handles of Body, Face, Edge and Vertex and the IDs of all objects of the topology) have an eye in the list of variables: a click draws them in the 3D view, each in its color, even a World in the middle of an operation. A `Vec3` is point and vector at once in the kernel and is therefore drawn as an arrow from the origin, the tip marked as a point. A `PCurve` without its surface lies in its parameter plane (u along x, v along y, z = 0). An ID (e.g. `EdgeId(16)`, also as the key of a map) is drawn in the first World among the variables of the selected frame, described with ID and name. If the mouse pointer rests on something drawn, a card shows which variable it is and which object (ID and name) the shape represents. The Command Toolbar of the debug tab hides the model on request so that the drawn variables can be seen alone. Drawn variables are redrawn on every stop and for every selected frame. For this, gdb calls functions of the debug server in the stopped kernel (`pm_server::debug`).

The source is highlighted as Rust. If the mouse pointer rests in the source of the selected frame on a variable or a field (e.g. `self.curve`), a card shows its type, its value with its members and, for a variable, where it is declared; a click on the declaration jumps to its line. Variables made of bytes (`Vec<u8>`, `&[u8]`, `[u8; N]`) have a `T` in the list: a click shows their content as text (UTF-8, invalid bytes as `\xNN`, at most the first 4096 bytes), read anew on every stop. Both are provided by two gdb commands that the debug bridge loads into gdb (`app/apps/web/server/gdb-commands.py`). The left column and the source can be resized by dragging their edges (or with the arrow keys when the edge is focused); the sizes survive a reload.

**Production build:**

```sh
npm run build
```

The result is in `apps/web/dist`.

## Checking

The slow steps of the gate run side by side with one command, from anywhere in the repository:

```sh
tools/gate.sh
```

It builds the kernel's tests and then the debug server (two calls of cargo, one after the other, as a build holds the lock of the build directory), starts the lints over WebAssembly at once (they build into their own directory), and then runs `tools/kernel_tests.sh`, `cargo dylint --all -- -p pm-wasm --target wasm32-unknown-unknown` and `npm run e2e` side by side, each under its own memory limit of 6 GiB. It prints a line when a step ends, then the summary of every step that passed and the whole output of every step that failed, and fails if a build or a step failed. The fast checks below (`cargo fmt`, `cargo clippy`, the native lints, `npm run check`) run on their own.

Kernel, in the directory `kernel/`:

```sh
cargo fmt --all -- --check
cargo clippy --workspace --all-targets -- -D warnings
../tools/kernel_tests.sh
cargo dylint --all -- --all-targets
cargo dylint --all -- -p pm-wasm --target wasm32-unknown-unknown
```

`cargo dylint --all -- --all-targets` runs the own lints from `kernel/lints/`, also over binaries, benches and examples (builds of tests stay excluded). `float_comparison` reports comparisons of floating-point numbers outside `pm-numerics`; it warns until a crate has no message any more and forbids it there. `python3 tools/float_comparisons.py` counts the messages per crate (`--places` lists them). The UI tests of a lint run in its directory with `cargo test` (e.g. in `kernel/lints/float_comparison/`).

`cargo nextest run --workspace` runs all tests of the kernel, each in a process of its own and as many side by side as the machine has processors; the integration tests of `pm-testing`, which hold the longest tests, start first (`kernel/.config/nextest.toml`). nextest does not know the examples of the doc comments; they run with `cargo test --workspace --doc`, one crate after the other on about one processor. `tools/kernel_tests.sh` runs both: it builds the tests and the libraries once (`cargo nextest run --workspace --no-run`), then runs the tests and the doc tests side by side, against that build, so that the doc tests take the processors the tests leave free instead of running after them. It shows the output of the tests as they run and that of the doc tests at the end, and fails if either fails. `cargo test --workspace` checks both together and stays valid, but runs one test binary after the other, and each waits for its longest test: on 16 processors the tests take about 4.5 minutes this way instead of 2.

The test run also runs all part tests, spread over all processors; none may fail. Changed tests pass and are listed. Individually and with approval:

```sh
cargo run -p pm-testing                     # all part tests: verdict, runtime, failures and changes
cargo run -p pm-testing -- extrude/blind    # only the tests in extrude/blind/ (or the test of this name)
cargo run -p pm-testing -- approve          # writes the snapshots of the changed tests (never the failed ones)
cargo run -p pm-testing -- approve <name>…  # also the named ones that fail only on counters above the tolerance
cargo run -p pm-testing -- --jobs 1         # one test after the other instead of one per processor
```

`run`, `approve` and `step` run as many tests side by side as the machine has processors (`--jobs <n>` chooses another number). The verdicts do not depend on it, the times do: tests that run side by side share the machine. The sum of the times in the last line is therefore only comparable between runs with `--jobs 1`, and `--perf` always runs one test after the other.

Besides the parts, the tests of the intersection of two faces (SSI tests) run under `kernel/parts/ssi/`: every `<name>.ssi.toml` describes two sheets of one face each (surface, polygon in (u, v), facing) and optionally points `through`; the runner intersects the faces individually and records result and counters in `<name>.snap.json`. Besides its expectations, every SSI test checks what holds for every pair: symmetry (b with a gives the same as a with b), mirroring (the mirror images of both faces at the plane x = 0 give the mirror image of the result) and divisibility (the halves of the region together give the whole). The format is in the module comment of `crates/testing/src/intersection.rs`. `run`, `approve` and the filters apply to both kinds.

A filter is the whole name of a test or a directory of tests (`extrude` or `extrude/` for everything below), never just the beginning of a name: `extrude/blind/b` does not match `extrude/blind/box`. If a filter matches no test the command takes, the command ends with status 2 and names the filter instead of reporting an empty run.

A test can have a budget: `[budget]` with upper limits for counters (`surface_evaluations = 20000`, name of the counter in snake_case, sum over the test) and times (`[budget.time_ms]` with `"Fillet 1" = 30` per feature of a part test, `time_ms = 12.0` for the intersection of an SSI test). A counter above its limit makes the test fail everywhere. A time is checked only on request, with `--perf` in the release build (`cargo run --release -p pm-testing -- run --perf`, on a machine on which nothing else runs), as the median of 5 runs without trace, and fails only 15% above the budget; times below 10 ms are not checked. Without `--perf` every time is measured once and reported against its budget (`over budget`) without the test failing: the verdict before a commit does not depend on the load of the machine. `run` names time and budget per test. A budget is never approved but changed in the file of the test.

The last line of `run` names the sum of the feature times of all part tests of the run (without trace, measured once), the measure of a whole run.

The time and the counters of every single intersection are measured by `calls`: it builds the part of every part test once with the trace at the level `Calls`, at which every call of an intersection of two surfaces and of a curve with a surface is a span with the kinds of both objects and the path of the search, and measures it on the monotonic clock of the trace (the load of other processes is included; report times together with the load). Per kind it names count, sum, median, p95 and maximum, the calls above the target of a call (20 ms for two surfaces, 5 ms for curve × surface) grouped by kinds and path, and the slowest calls with test, feature and counters. It does not judge; all part tests take about 20 s. `calls` does not take SSI tests; a filter that matches only those matches no test for `calls`.

```sh
cargo run --release -p pm-testing -- calls                 # all part tests, the 10 slowest calls per kind
cargo run --release -p pm-testing -- calls --worst 30 bugs # the tests under bugs/, the 30 slowest
cargo run --release -p pm-testing -- calls --json > a.json # every call as JSON, to compare two runs
```

Where the time of a feature goes is shown by `phases`: it builds the part of every part test once with the trace at the level `Spans`, at which every phase of the kernel is a span (the Boolean with the table of the arrangement, the events of a pair, the intersection of two faces, imprinting, classifying and assembling; phase B of the blend with the blend of an edge, a piece, the change of supports and the path beyond; crossings, intersection and coincidence of two faces, fits, PCurves, the merging of faces and the check at the end of a feature). Over all features and per kind of feature (the name without number, e.g. `Fillet`) it writes the phases as a tree of the paths of their spans: per path, how often it was entered, the inclusive time, the exclusive time (the inclusive one without the spans directly inside it) and its share of the time of the features. The exclusive times add up to the time of the features; where slots of a parallel phase ran side by side, the exclusive time of the span around them is negative, by the time that saved. The times are those of the level `Spans`, with the load of the machine. It does not judge; all part tests take about 40 s. `phases` does not take SSI tests.

```sh
cargo run --release -p pm-testing -- phases                 # all part tests, the tables over all features and per kind
cargo run --release -p pm-testing -- phases fillet          # only the tests under fillet/
cargo run --release -p pm-testing -- phases --json > p.json # every path per kind as JSON
```

How long the parts take as a whole is measured by `open`: it opens the part of every part test as the UI does, one request per part from its bytes to the bytes of the reply (reading the file, regenerating every feature, tessellating at a chord of 0.0625 mm and an angle of 0.2 rad, encoding the views), each in a session of its own and one part after the other, three times by default. It writes per part the median and the beginning of the checksum of the reply, then the sum over the parts, their median, 90th and 99th percentile and largest, and the sum of every run. A change that only makes the kernel faster leaves every checksum as it was. Times are meaningful only for release builds on a machine on which nothing else runs; instructions counted with `perf stat` do not depend on the load. What the speed of opening a part should be, where it stands and what is open is in [doc/performance.md](doc/performance.md).

The time all parts take to build side by side (read the file, regenerate every feature, without checks or tessellation) is measured by `build`, on `--jobs` threads (by default one per processor), the parts starting in the order of two cost estimates known before building (the number of features and the size of the file). It writes the wall time, the sum of the times of the parts, the time the last thread ran beyond the mean (the tail) and the slowest parts. Instructions counted with `perf stat` on `--jobs 1` with `RAYON_NUM_THREADS=1` (an idle pool thread otherwise spins) are the measure that does not depend on the load of the machine. The release profile links the whole kernel as one unit and builds it for the processor of the machine (`lto = "fat"`, one codegen unit, `target-cpu=native` for `x86_64-unknown-linux-gnu`; the build for the browser is not affected), which makes a release build of `pm-testing` take about ten minutes, and the binary runs only on the same kind of processor. For a quick build, `CARGO_PROFILE_RELEASE_LTO=off CARGO_PROFILE_RELEASE_CODEGEN_UNITS=16 RUSTFLAGS=` in the environment of the build leaves both out; compare instruction counts only between binaries built the same way.

```sh
cargo run --release -p pm-testing -- build                       # all part tests on every processor
cargo run --release -p pm-testing -- build --jobs 1 --json       # one thread, every part with its time and start
```

```sh
cargo run --release -p pm-testing -- open                        # every part test
cargo run --release -p pm-testing -- open --runs 5 fillet        # five runs over the tests under fillet/
cargo run --release -p pm-testing -- open --json > o.json        # every time and checksum as JSON, to compare two builds
```

The comparison run of the special cases also does not run in the gate but as a command of its own after changes to the intersection computation or to the sewing in of blends. A special case is an optimization and must give the same as the general case. With the Cargo feature `verify-special-cases`, wherever the kernel takes such a shortcut, it additionally computes the general path and reports a bug (`Internal.Inconsistent`) if the two contradict each other or the general path fails. So far this checks the exclusion of closely joined pieces of a blend chain (`joined_closely`), in both parts: their intersection is computed anyway and must not have a branch in both pieces, and every crossing of a face intersection of the one piece with the other must belong to an end of this intersection. The model stays that of the special case, and the check does not count towards the counters of the feature; a counter can come out lower where the check filled a cache. Expected is: no test fails, no hash changes. The run takes about 46 s instead of 28.5 s for the features of the part tests; 16 s of that go to `fillet/round-over-a-hole-near-its-axis-keeping-its-rim`, the known limit of the general path (described at the exclusion in `stitch.rs`). The tests of `pm-operations` do the same check on every run.

```sh
cargo run --release -p pm-testing --features verify-special-cases   # all part tests with the check of the special cases
```

The robustness run of the intersection of two faces (`robust`, group R of the SSI plan) does not run in the gate but as a command of its own, e.g. nightly: from a seed it draws random pairs from seven families (plane, cylinder, cone, sphere, torus, bicubic NURBS with random control points, blend band) in a random rigid position, writes each in the format of the SSI tests and checks what holds for every pair: no bug, no failure, where an undecided region belongs (R1, with the share of pairs with a region per reason and per family), symmetry, mirroring and divisibility as in every SSI test (S13, the mirroring, S14), the sign of the distance on a grid of 512 × 512 against the result in both directions (R2), 8 rigid motions (R3), perturbations of the points by ±1 ulp and ±τ/2 (R4, only reported), the corner of the model space (R5) and the time per pair against three times the target of its class (R6). Pair `k` depends only on the seed and on `k`: `--pair k` computes it alone, `--pair k --toml` writes its file, which runs unchanged as an SSI test under `kernel/parts/ssi/`. The run ends with status 1 if a pair has a finding; the times depend on the load. 10,000 pairs take about half an hour on 6 threads.

```sh
cargo run --release -p pm-testing -- robust                          # 10,000 pairs, seed 1, one thread per processor
cargo run --release -p pm-testing -- robust --seed 7 --pairs 500 --threads 6
cargo run --release -p pm-testing -- robust --json > r.json          # every pair as JSON
cargo run --release -p pm-testing -- robust --report r.json          # the text of a stored run
cargo run --release -p pm-testing -- robust --pair 257 --toml > ssi/p257.ssi.toml   # a finding as an SSI test
cargo run --release -p pm-testing -- robust --pair 3883 --toml --motion 0 > ssi/p3883m0.ssi.toml   # a finding of R3
```

The round trip through STEP (`step`) also does not run in the gate but before a push or after a change to the writer, the reader or the import: it builds every part test that builds, writes its solids as a STEP file, reads them back with the kernel's reader and compares body by body counts (shells, faces, edges, vertices and one vertex more per ring edge), volume, area and center of mass with the tolerances that the uncertainty of the file and the measurement leave, and face by face loops, lanes and area. It ends with status 1 as long as a body does not come back, and names each with its deviations and the kinds of its surfaces; over all part tests it takes about 12 minutes in the release build. In the gate it runs on five part tests (`crates/testing/tests/step.rs`), over all of them as an ignored test.

```sh
cargo run --release -p pm-testing -- step                         # all part tests
cargo run --release -p pm-testing -- step --out <directory> loft  # the tests under loft/, keeping the files
cargo test --release -p pm-testing --test step -- --ignored        # the same run as a test
```

The tests compare nothing digit by digit. Counts, names and the outcome of a test are exact; everything measured has a tolerance, against the expectations as against the snapshot:

| Quantity | Tolerance |
|---|---|
| Volume | 1% |
| Area | 1% |
| Center of mass, corners of the box | 1% of the diagonal of the box |
| Counters of a feature | ±60% of the snapshot, at least 20 counts |
| two runs of the same part (trace off, on, full) | every vertex within the distance of two equal shapes (twice the largest local tolerance) |
| result of an SSI test | every point and every sample point within the same distance |

What lies within the tolerance is unchanged and needs no approval. A counter outside its tolerance, upward as well as downward, makes the test fail. If the different work is intended (e.g. a cheap step more often instead of an expensive one), `approve` with the names of the tests approves it; every other failure stays one.

A new part test is created in the tab `Debug` with "Save as test" or with `cargo run -p pm-testing -- new <feature>/<name> --description "…" < part.part.json`. Both write the part and a `<name>.test.toml` with the expectations suggested from the result (`[fails]` with `feature` and `error` for a part that must fail; `[[bodies]]` with `name`, counts, `volume`, `area`, `centroid`). Check the values by hand, preferably against computed ones, then approve. A part from a hand-written FeatureScript program (in the form of the library) is produced by `cargo run -p pm-testing -- translate < program.fs > part.part.json`. A part with a Subd feature holding one of the cages of the tests of `kernel/parts/subd/` is produced by `cargo run -p pm-testing -- subd <case> > part.part.json` (the cases are the names of the tests; the cages are built in `crates/testing/src/subd_parts.rs`, and `crates/testing/tests/subd.rs` checks that the files of the directory are what the command writes, that their numbers are those of a fine mesh of the complex, and what holds of every Subd body). The dev server does not reload changed files under `apps/web/server`; restart it after a change there.

A bug report becomes a regression test as soon as the bug is fixed: `cargo run -p pm-testing -- new bugs/<name> --description "…" < ../bug-reports/<timestamp>/attempted.part.json` (or `part.part.json` if nothing was attempted), check the suggested expectations, approve. `new` rejects a part that still aborts with a bug: a bug is never the expected result.

The library builds the parts of the dataset CADFS and compares them with the STEP files that Onshape built from the same programs. Download once (the three files from `kernel/library/manifest.toml`, 8.2 GB; needs `hf`), then in the directory `kernel/`:

```sh
cargo run --release -p pm-testing -- library fetch --data <data>           # download and check checksums
cargo run --release -p pm-testing -- library verify --data <data>          # only the checksums
cargo run --release -p pm-testing -- library run --data <data>             # 5000 parts evenly distributed, about 20 s
cargo run --release -p pm-testing -- library run --data <data> --limit 500 # fewer parts
cargo run --release -p pm-testing -- library run --data <data> --unlimited # all 382,609 parts, well over an hour
cargo run --release -p pm-testing -- library run --data <data> <id>…       # individual parts
cargo run --release -p pm-testing -- library audit --data <data> --out <directory> --ids <file>  # check the shape against the reference, writes audit.json
```

The run writes the results per chunk to `kernel/library/results/` and the report to `kernel/library/report.md`; both are committed with the code. It reads the fonts of the texts (`skText`) from the directory `fonts` next to `<data>` or from `--fonts <directory>`; which fonts these are and where they come from is in [doc/sketch-text.md](doc/sketch-text.md).

The prepared programs can differ from the original models: for example, mirrored circles lack the original running direction, although their queries keep the old sense. For the comparison with the original models there is therefore a separate manifest. It adds the sketch metadata, restores circle directions for queries and uses the original STEP references. Missing or ambiguous directions are rejected as `Unsupported` when used. The geometry of primitive sketch elements serves for the assignment; generated names and suffixes do not determine a direction.

```sh
cargo run --release -p pm-testing -- library fetch --data <data> --manifest library/original/manifest.toml
cargo run --release -p pm-testing -- library verify --data <data> --manifest library/original/manifest.toml
cargo run --release -p pm-testing -- library run --data <data> --manifest library/original/manifest.toml --limit 10000
```

This run writes next to its manifest into `kernel/library/original/`, independently of the existing comparison of prepared programs. Both use the same fixed dataset revision and the same ID selection. The original comparison needs four files (about 13.4 GB, partly shared with the prepared comparison). Its metrics are not directly comparable with those of the prepared comparison because of the different input data and references. `--out <directory>` overrides the output target for both. A single program with original sketch data can be exported with `cargo run --release -p pm-testing -- translate --sketches sketch-info.json < program.fs > part.purr`.

For external kernel comparisons, `target/release/reference_metrics <part.step>` measures a reference file independently and prints the number of bodies and faces as well as volume in mm³ and surface area in mm² as JSON.

`cargo test -p pm-protocol` writes the TypeScript types of the protocol to `app/packages/protocol/src/generated` along the way; `npm run generate` in `app/` regenerates them together with the index.

UI, in the directory `app/`:

```sh
npm run check      # TypeScript, oxlint, Prettier, Vitest
npm run e2e        # end-to-end tests in Chromium, against the native kernel behind the debug server
npm run e2e:wasm   # the same tests against the kernel as WebAssembly in a web worker (builds the module first)
```

The tests run against the app as built for them (`npm run dev:native -- --built`: optimized as for production, with the app on the window for the tests to read), which Vite's preview server serves. The gate runs `npm run e2e`: the tests take as long on either kernel, and the debug server builds in seconds after a change of the kernel, where the WebAssembly module takes minutes. The end-to-end tests run side by side, one page per two threads of the processors and at most six (each page takes up to about 0.65 GiB, and everything runs under a limit of 6 GiB), each page with its own kernel: a session of the debug server, which handles the requests of different sessions side by side and those of one session one after the other, or an instance of the WebAssembly module.

For the end-to-end tests Playwright needs its browser once: `npx playwright install chromium`.

## Docs

The documentation of the kernel is generated from the code: `npm run docs` in `app/` builds it into `kernel/target/walkthroughs`, the command `Docs` in the tab `Debug` opens it (see above). How it is written is in [doc/writing-docs.md](doc/writing-docs.md). How the icons of the UI are drawn and how a new one is created is in [doc/ui/icons.md](doc/ui/icons.md). How part files of the earlier application are opened, and the designs of the features this needs, is in [doc/fwpart-compatibility.md](doc/fwpart-compatibility.md).

## Contributing

The rules for code, architecture, language and documentation are in [AGENTS.md](AGENTS.md) (`CLAUDE.md` is a symlink to it). In short: everything in the code is English, and so is the documentation; every public function states its contracts; every number is a named and explained constant; the kernel computes deterministically; text for the user always comes from the i18n.
