# Icons

The icons of the UI are in `app/packages/ui/src/icons.tsx`: each icon is SVG markup on a grid of 24 × 24 units, the component `Icon` draws it at the size the CSS of its container prescribes. This document describes the rules by which the icons are drawn, and how a new icon is made.

## Sizes in the app

An icon must be legible at every size at which the app shows it (`styles.css`):

| Place | Size in px |
|---|---|
| Command Toolbar (`.cm-btn`), check mark and cross at the edge of the 3D view (`.cc-btn`) | 26 |
| segments of a panel of the Command Toolbar (`.cm-seg`) | 22 |
| header of the Feature Settings, dimension editor, title of the bug report | 22 |
| buttons in the 3D view (`.hud-btn`), title of the debugger | 20 |
| title bar (`.tb-btn`) | 19 |
| tabs of the left column, toasts | 18 |
| feature tree, sections of the Feature Settings, context menu | 17 |
| small buttons in lists and in the debugger, the button of the search of commands (`.cm-search-open`) | 14–16 |

The title bar is dark in both themes; everything else is light in the light theme and dark in the dark one (see [themes.md](themes.md)). A disabled button in the Command Toolbar shows its icon with the opacity 0.35.

## Rules

**One color rule for all icons:** grey (or the current text color) is what already exists; the accent is what the command creates or changes. So Extrude shows a blue body on a grey plane, Revolve a blue cylinder missing a quarter, with its grey axis, Sweep a blue curved bar starting at the grey profile, Hole a grey block with a bore whose wall and rim are in the accent, Mirror a grey body, the mirror plane and its blue mirror image, Linear Pattern a grey cube and two blue ones in a row, Circular Pattern a grey axis with a dashed track, a grey cube and three blue ones on it, Transform a small grey cube, an arrow in the accent and the moved body in blue, Parallel a grey reference line and a blue line that is made parallel.

The icons belong to seven families:

| Family | Visual language | Icons |
|---|---|---|
| volumes and planes | isometric, faces shaded, outline in `INK` | `part`, `solidBody`, `sheetBody`, `views`, `viewFront`, `viewTop`, `viewRight`, `viewIsometric`, `displayShadedWithEdges`, `displayShaded`, `displayWireframe`, `plane`, `planes`, `normalTo`, `extrude`, `revolve`, `sweep`, `boolean`, `mirror`, `linearPattern`, `circularPattern`, `transform`, `subd`, `fillet`, `chamfer`, `moveFace`, `rebuildFace`, `freeform`, `draft`, `lip`, `pipeCut`, `mutualTrim`, `enclose`, `hole`, `rib`, `massProperties`, `xray`, `measure`, `section`, `draftAnalysis`, `continuity`, `appearance`, `sketch`, `spatialSketch`, `transformSketch`, `linkedSketch`, `exitSketch`, `pierce`, `silhouette`, `convert`, `origin`, `assembly`, `insertComponent`, `newComponent`, `editInContext`, `exitInContext`, `updateInContext`, `componentLinearPattern`, `componentCircularPattern`, `mirrorComponents`, `moveComponent`, `explodedView`, `replacePart` |
| analyses | flat, with what the analysis shows in the accent | `zebra`, `contours`, `sides`, `curvature`, `comb` |
| sketch and constraints | flat; reference thin and grey (`REFERENCE`), what is created or constrained wide (`ACTION`) in the accent, points as discs in `INK` with a rim in `PAPER` | `line`, `rect`, `polygon`, `circle`, `ellipse`, `arc`, `threePointArc`, `spline`, `controlPointSpline`, `conic`, `insertSplinePoint`, `raiseSplineDegree`, `convertSpline`, `showHandles`, `bridge`, `sketchText`, `point`, `trim`, `split`, `extend`, `sketchFillet`, `sketchChamfer`, `sketchMirror`, `sketchLinearPattern`, `sketchCircularPattern`, `dimension`, `construction`, `offset`, `horizontal`, `vertical`, `parallel`, `perpendicular`, `collinear`, `tangent`, `curvatureContinuous`, `g3`, `tangentChain`, `equalLength`, `equalRadius`, `pointOnCurve`, `coincident`, `midpoint`, `symmetric`, `concentric`, `fix`, `floatComponent`, `editCurve` |
| mates | flat like the sketch relation of the nearest meaning, whose lines become the parts: the part that stays a plate in `GREY_LIGHT` with a rim in `REFERENCE`, the part the mate places a plate in `ACCENT_LIGHT` with a rim in the accent, both `PART_RIM` wide; the relation's sign in its colours | `mateCoincident`, `mateParallel`, `matePerpendicular`, `mateTangent`, `mateConcentric`, `mateLock`, `mateDistance`, `mateAngle`, `mateProfileCentre`, `mateSymmetric`, `mateWidth`, `matePath`, `mateLinearCoupler`, `mateCam`, `mateSlot`, `mateHinge`, `mateGear`, `mateRackPinion`, `mateScrew`, `mateUniversalJoint` |
| operations on bodies | flat like a Venn diagram: the bodies as circles, the reference thin in `REFERENCE`, the result with rim `ACTION` in the accent and filled in `ACCENT_LIGHT` | `operationNew`, `operationAdd`, `operationRemove`, `operationIntersect` |
| controls | lines in `currentColor` (`LINE_WIDTH`) with at most one accent, so that they also work on the dark title bar | title bar, navigation, feature tree, menus, debugger, e.g. `new`, `newAssembly`, `open`, `save`, `download`, `importStep`, `exportStep`, `exportStl`, `undo`, `fit`, `show`, `edit`, `breakLink`, `search`, `stepOver`, `debug`, `bugReport`, `bom`, `copy`, `paste`, `copyComponent`, `makeIndependent`, `updateFromLibrary` |
| states | the signal colors of the application | `ok`, `cancel`, `warning`, `error`, `info` |

`origin` follows the color rule like the other switches of the view (`planes`): the axes the command shows are in the accent, the origin is a point in `INK`. The origin in the 3D view keeps its own color.

`flip` (reverse direction) shows a plane from the side, the previous arrow in `REFERENCE` and the reversed one in the accent.

### Volumes and planes

- **Projection:** isometric, without vanishing points. x points to the lower right, y to the lower left, z up; edges in x and y lie at 30° to the horizontal, equal lengths in x, y and z stay equally long. A point (x, y, z) lies on the screen at

  ```text
  sx = ox + (x − y) · cos 30° · k
  sy = oy + (x + y) · sin 30° · k − z · k
  ```

  with the scale k and the offset (ox, oy) that centers the drawing in the grid.
- **Light from above:** for a cuboid three faces are visible, the top one (z = max), the one on the left in the image (y = max) and the one on the right in the image (x = max). Existing geometry has `GREY_LIGHT` on top, `GREY_MID` on the left, `GREY_DARK` on the right; geometry the command creates correspondingly `ACCENT_LIGHT`, `ACCENT_MID`, `ACCENT_DARK`. The order is never swapped, so that all bodies are lit the same. Inner faces (the walls of a pocket, the wall of Hole) get the shading of the outer face with the same normal.
- **Outline:** silhouette and visible edges in `INK` with the width `OUTLINE`; hidden edges only where they carry the message (X-Ray), dashed in the accent. The edges of the faces a command makes may be drawn in the accent instead, where `INK` would cut a small face into streaks at 16 px: `fillet`, `chamfer`, `rib`.
- **Circles:** a horizontal circle with radius r becomes the axis-parallel ellipse with the semi-axes √(3/2) · r · k and √(1/2) · r · k. A circle in another plane is drawn as a sequence of cubic Béziers: split the arc in 3D into pieces of at most 90°, set the control points of each piece at the distance 4/3 · tan(Δ/4) · r along the tangents and project the four points. The projection is affine, so the curve stays exact.
- **Cylinders** with a vertical axis: the silhouette lines lie at the angles −45° and 135° of the circle (there the tangent on the screen is vertical).
- **Planes** (base planes, sketch planes) are rhombi of the projection: a plane the command creates or shows in `ACCENT_LIGHT` with a rim in the accent; the plane a sketch lies on in `GREY_LIGHT` with a rim in `REFERENCE`. Several planes (`planes`) lie on top of each other, the lower one in `ACCENT_MID`, so that the two separate.
- **Standard views** show the cube of `part`; the face the view looks at is in `ACCENT_MID`, independently of its lighting (the top face in `ACCENT_LIGHT` would be too pale next to `GREY_LIGHT`). The isometric view has all three faces in the accent, the menu of the views (`views`) a grey cube with an arrow in the accent that leads around it.
- **Display modes** show the cube of `part` and have in the accent what the view shows: `displayShadedWithEdges` grey faces with edges in the accent, `displayShaded` faces in the accent without outline, `displayWireframe` only the edges in the accent, including the three hidden ones, without faces.
- **Mass properties** shows a grey isometric body with center of mass and three axes in the accent.
- **X-Ray** is a grey cube under a magnifying glass, in which the hidden edges appear dashed in the accent.
- **Measure** shows a grey cube with a dimension in the accent above it, extension lines to its corners and arrowheads.
- **Section** shows a grey block cut open at a plane: the section face in `ACCENT_MID`, the plane as a frame in the accent around it.
- **Draft analysis** (`draftAnalysis`) shows a grey truncated pyramid whose side faces (the checked faces) are shaded in the accent, and the draft direction as an arrow in the accent pointing up.
- **Draft** (the feature, `draft`) shows the cube of `part` after its two visible sides were tilted in about their bottom edges: the top in `GREY_LIGHT`, the tilted sides in `ACCENT_MID` and `ACCENT_DARK`, and the silhouette of the cube before as a dashed guide in `GUIDE`, so that the tilt reads without an arrow and the icon differs from the draft analysis, whose arrow is the pull.
- **Lip/Groove** (`lip`) shows the cube of `part` hollowed and open at its top: the outer walls and the rim outside the lip grey, and a lip raised on the rim along its inner edges in the accent, its top in `ACCENT_LIGHT` and its two visible sides in `ACCENT_MID` and `ACCENT_DARK`, set back from the outer edge by the rest of the rim, so that it reads as a band standing on a rim. One icon for both kinds, as one feature token is. At 16 px the box with the raised band reads; the opening inside the band does not.
- **Pipe Cut** (`pipeCut`) shows the cube of `part` with a strip cut along the edge between its top and its screen-left side: the strip on both faces in the accent (`ACCENT_LIGHT` on the top, `ACCENT_MID` on the side), a fifth of the edge length of the cube wide on each, bounded by lines in the accent, and on the middle of the edge the ball that runs along it, shaded in three tones of the accent as in `curvature` and outlined in `INK`. At 16 px the accent band over the edge with the ball reads as a cut along an edge.
- **Continuity** shows the top and the left face of a grey block, the edge between them wide in the accent and on it the plotted deviations as bars with their envelope.
- **Rib** (`rib`) shows a grey L-bracket in the cube of `part`, a floor (z from 0 to 3) and a wall standing on it (x from 0 to 3), thick enough that their faces keep their greys at 16 px, and between them, across the middle (y from 3.5 to 6.5), one solid triangular web in the accent: its face towards the viewer in `ACCENT_MID`, its slope, the visible thickness, in `ACCENT_DARK`. The edges of the web are in the accent (see the outline above). The web reaches 9 along floor and wall, short of their ends, so that its edges do not lie on theirs, and its far side lies back far enough (y ≥ half the reach beyond the plates) that the inner corner of the L stays on the silhouette.
- **Rebuild Face** (`rebuildFace`) shows the cube of `part` whose top face is rebuilt: the face in `ACCENT_LIGHT` with the lines of its new 3 × 3 net in the accent (`GUIDE_WIDTH`), its edges in `INK`, because they are kept. **Freeform** (`freeform`) shows a grey slab (the lower part of the cube of `part`, 4 of 10 high) whose top face bulges up as a dome in `ACCENT_LIGHT`: its silhouette in the accent, two of its iso-curves through the top in the accent (`GUIDE_WIDTH`), the edges of the slab, which stay, in `INK`, and the lifted control point as a highlighted point at the top. The dome is drawn by its silhouette and its iso-curves at the middle as Béziers through the projected points of a height field sin · sin over the top face, not computed as a surface.
- **3D sketch** (`spatialSketch`) shows a plane in `GREY_LIGHT` with a curve in the accent that starts on it and rises into space, its height dropped to the plane as a dashed guide, so that it differs from `sketch`, whose profile lies in its plane.
- **Material and light** (`appearance`) shows the cube of `part` entirely in the accent with a white highlight stripe (`HIGHLIGHT`) on the top face: the appearance the command gives.
- **Zebra** is a sphere in `GREY_LIGHT` with curved stripes in the accent, **Contour lines** (`contours`) is a hill seen from above in `GREY_LIGHT` with two closed lines of equal height in the accent, **Sides** (`sides`) a sheet in `GREY_LIGHT` whose corner is folded over and shows its back in `ACCENT_DARK`, **Curvature** a sphere in three shades of the accent, lighter toward the light side, **Comb** a grey curve (`REFERENCE`) with teeth in the accent and its envelope wide in the accent.
- **Lighting** (section Light) is a sun: rays in the text color, the disc in the accent.

### Sketch and constraints

- The created or constrained element has the width `ACTION`, the reference the width `LINE_WIDTH` in `REFERENCE`, guide lines (radii, projection rays) the width `GUIDE_WIDTH` in `GUIDE`, mostly dashed.
- Points are discs with radius 1.75 in `INK` and a rim in `PAPER`, so that they stand out from lines that pass through them; a highlighted point (the created point, the point of Coincident) is larger and in the accent.
- No 3D: sketch icons are flat like the sketch itself.
- Splines: a spline by control points shows its control polygon dashed in `GUIDE`, its points off the curve; a spline through points has its points on the curve. `editCurve` draws the input curve in `REFERENCE` and the edited curve in the accent over its control polygon, the moved control point as a highlighted point with an arrow in the accent. A command that keeps the shape of a spline (insert a point, raise the degree, convert, show handles) draws the curve in `REFERENCE` and what it adds in the accent.
- A conic shows its two legs dashed in `GUIDE` up to the apex, its points on the curve and the apex off it.
- Continuity above tangency shows the curvature comb (teeth `OUTLINE`, envelope `ACTION` in the accent) under a reference curve continued by the constrained one: G2 with an envelope that meets in a corner at the joint, G3 with one that runs through it smoothly.

### Mates

- Each mate is drawn from the relation of the nearest meaning, its lines thickened into plates, so that the two read as related beside each other and apart at a glance: coincident a plate on the face of another, the face they share wide in the accent with the relation's point; parallel the relation's two lines as plates; perpendicular a plate standing on another with the right angle; tangent a plate on a round with the point of contact; concentric a pin on the axis of a round part with the common centre; lock a padlock whose body is the two parts; distance two plates with the dimension between them; angle a plate turned up from another with the dimension as an arc; profile centre a square centred on a larger one on their centre lines; symmetric two mirrored plates beside the dashed plane; width a tab in the middle of a groove; path a plate whose point rides on a curve; linear coupler two plates whose travels are arrows of different length.
- The mechanical mates have no relation of their meaning and are drawn by the same rule from the machine element: a flat follower on a cam, a pin in the slot of a plate, two leaves on one pin, two wheels in mesh, a pinion on a rack, a bolt through a nut, two shafts bent at the cross of a joint.
- A plate is at least 4 units wide, so that its fill stays visible inside its rim at 16 px. A part too small for a fill (a pin) is a disc in the accent with a rim in `PAPER`, like a highlighted point; centres and pivots are the points of the relations. A line that stands for a part and has to show on the dark title bar too (the shackle of the lock) is in `REFERENCE`, not in `INK`.
- The command Mate and the page of a mate show `mateCoincident`.
- The set was checked on a contact sheet (each mate beside its relation at 16, 26, 48 and 96 px, at 19 px on the title bar and disabled, and the 16 px ones enlarged) and signed off by the coordinator in the user's absence on 2026-12-10.

### Controls and states

- Lines in `currentColor` with the width `LINE_WIDTH` (that is the default of the component, an element then needs no attributes of its own), round ends and corners.
- An accent marks what it is about (the plus of `new`, the content of `save`, the arrow of `exportStep` and `exportStl` that leads out of the file to another system, turned in `importStep` to lead into it, the arrows of the debugger steps). Fills only in `ACCENT_LIGHT`, so that the icon works on light and dark backgrounds.
- States: confirm in `OK`, cancel and error in `ERR`, warning in `WARN` on `WARN_FILL` with its mark in `WARN_MARK`. Symbols on colored discs (exclamation mark, check mark) in `PAPER`.

### Colors and widths

All colors and widths the set shares are constants in `icons.tsx`; an icon uses no others. The coordinates in the bodies are the drawing itself and are not named.

Colors of lines and marks, dark on the light ground and bright on the dark one:

| Constant | Light | Dark | Meaning |
|---|---|---|---|
| `A` | `#0b74dc` | `#82c2ff` | accent: what the command creates or changes |
| `INK` | `#2a3442` | `#f0f4fa` | outlines of volumes and planes, points |
| `REFERENCE` | `#7f8a99` | `#b0bac8` | reference geometry in sketch icons, rims of grey plates |
| `GUIDE` | `#97a1ae` | `#97a3b3` | guide lines |
| `GHOST_LINE` | `#06756b` | `#5fdccf` | dashed outline of a ghost |

Colors of faces, pale on the light ground and deep on the dark one:

| Constant | Light | Dark | Meaning |
|---|---|---|---|
| `GREY_LIGHT`, `GREY_MID`, `GREY_DARK` | `#f2f4f7`, `#c8cfd9`, `#9ca7b6` | `#47515f`, `#37404c`, `#2a323c` | top, left, right face of existing geometry |
| `ACCENT_LIGHT`, `ACCENT_MID`, `ACCENT_DARK` | `#c2ddfa`, `#69a9ee`, `#2b7fd4` | `#19549a`, `#154478`, `#11345c` | the same faces in shades of the accent; `ACCENT_LIGHT` also for flat shapes |
| `GHOST_LIGHT`, `GHOST_MID` | `#bfeee9`, `#7ddbd2` | `#1f6660`, `#17504b` | faces of a ghost |

The rest:

| Constant | Light | Dark | Meaning |
|---|---|---|---|
| `PAPER` | `#ffffff` | `#1d232c` | rim of points, symbols on colored discs: the ground of the panels |
| `OK`, `ERR`, `WARN` | `#2da44e`, `#d1242f`, `#b58100` | `#3fb950`, `#ff6b6b`, `#d9a520` | states (`--ok`, `--err`, `--warn`) |
| `WARN_FILL`, `WARN_MARK` | `#f5c542`, `#2a3442` | the same | the triangle of a warning and its mark |
| `HIGHLIGHT` | `#ffffff` | the same | the reflection on a glossy face |

The colors that differ are variables of the stylesheet (`--icon-…`), and the constants name them. On the dark title bar and on a toast, `A` is the accent of that place. A line never takes a color of faces, and a mark (a stripe, a point) is never filled with one: it would be lost in one of the themes. The exception is shading within a face: the seams between the strips of a curved sheet, the sheen and the shade on a torus or a pipe. `icon-colors.test.tsx` checks in both themes that the lines have a contrast of at least 3 : 1 with the ground and with the faces they bound, and that the top of a body is its lightest face.

| Constant | Value | Meaning |
|---|---|---|
| `LINE_WIDTH` | 1.6 | lines in `currentColor` |
| `OUTLINE` | 1.1 | outlines of volumes and planes: thinner than lines, so that small faces keep their color |
| `ACTION` | 1.9 | what a sketch command creates |
| `GUIDE_WIDTH` | 1 | guide lines |
| `PART_RIM` | 1.4 | rims of the parts of a mate: as wide as their fill stays visible inside it at 16 px |

### Grid and margin

The drawing, including its strokes, stays within the range of about 1.5 to 22.5 and is optically centered. An icon does not fill the grid completely; comparable icons (e.g. all cubes) have the same size.

## Creating an icon

1. **Choose the family** and look at the two nearest finished icons of the same family, e.g. `extrude` and `revolve` for a new feature. The new icon takes over their projection, size, widths and colors (lines in colors of lines, faces in colors of faces); it only adds what explains the operation.
2. **Draw:** a base body or base figure plus a hint at the operation, no decoration, no text, no gradients or shadows. Volumes are computed with the projection above, not by eye. The coordinates are computed with a throwaway script (e.g. Python or TypeScript) that knows the projection, arcs as Béziers and cuboids with their three faces; the result is SVG markup with at most two decimal places.
3. **Order in the markup:** first the faces from back to front, then the outlines. A face without an outline gets `stroke="none"`, otherwise it inherits the line of the component. Every path begins with `M`; without the move the browser draws nothing of it.
4. **Insert:** as an entry in `BODIES`, colors and widths via the constants (`${INK}`, `${OUTLINE}` …), lines at most 120 characters (long bodies as template strings joined with `+`, split at elements or commands of the path).
5. **Look:** every new or changed icon at 16, 26, 48 and 96 px on the panel in both themes, at 19 px on the dark title bar and disabled (opacity 0.35), ideally next to the neighbors of its family on a contact sheet (an HTML page with the icons that Playwright captures as a PNG). At 16 px the operation must still be recognizable. Checked are perspective and shading, occlusion, transitions of arrowheads, too fine details and the size compared to the neighbors.
6. **Check:** `npm run check`. `icons.test.tsx` ensures that every icon is valid SVG, every path begins with a move and no color or width stays empty.
7. **Sign-off:** the contact sheet goes to whoever is responsible for the UI; only after their approval does the icon go into the code.

## Decisions

**The markup in `icons.tsx` is the only source.** Rejected were (a) a generator in the repository that creates the icons from code: generator and result would be two sources of the same drawing, and every manual correction of the result would be lost on the next run; and (b) SVG files per icon: they would need one import per icon and a resolution of the color constants of their own, without the drawings becoming easier to maintain. Calculation aids for projection and arcs therefore stay throwaway scripts.

**Own rules, no adopted icons.** Grid, projection, colors, widths and every drawing are our own work here. Foreign icons, screenshots or their coordinates never serve as a template, not even as a hidden reference, so that the set is not subject to a foreign license.

**The dark theme mirrors the light one: deep faces, bright lines.** One drawing serves both themes, and the constants name variables of the theme. An outline has to stand out from two sides at once, from the ground and from the face it bounds; that works only if both lie on the same side of it, so on a dark ground the faces are deep too. The top stays the lightest face. Rejected were (a) faces of middle lightness, on which neither the light ink nor the accent stands out; and (b) the pale faces of the light theme in both themes with bright outlines: an outline is then lost on its face, a second ink and a second accent are needed for what lies on faces, and every path that touches both has to be split.

**SubD icons.** The 71 icons of the SubD mode (`subd*` in `icons.tsx`) are drawn by the rules above, were checked on a contact sheet at 16, 26, 48 and 96 px and were signed off by the user on 2026-12-08. They share one family: an isometric quad grid in grey for what exists and in the accent for what the command makes. The icon `search` of the search of commands, a control icon, was signed off by the user on 2026-12-08 as well.