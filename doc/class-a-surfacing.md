# Class A surfacing

Status: signed off as a whole; what is built and what is not stands in the section [State of the implementation](#state-of-the-implementation).

This document specifies how surfaces are shaped by their control points, aligned with each other, laid out as light four-sided patches and judged, and how that work appears in the feature tree. It builds on [freeform.md](freeform.md), which defines the net of a Face, its held Edges and the base fit, and changes two of its decisions (section [What changes in Freeform](#what-changes-in-freeform)).

## Goal

A designer brings an existing Face into form, makes it lighter and softer, lays new patches between sheets and joins them with G0 to G3, by dragging in the view, with the error in sight, and finds a tree afterwards that still says what was decided.

## Principle

**1. The tree holds decisions, not strokes.** One Freeform stands for all the shaping of a Face at one place of the tree. A stroke (a drag, an evening out) is summed into the one **layer** of the feature: a displacement per control point. Strokes are undone one by one while the page is open; the tree never lists them. What the user names or drives by a variable stays an **entry** of its own.

**2. One net, one solver.** Rebuilding, softening, sculpting and aligning are one feature, because they answer one question: which net describes this Face. They are the parts of a Freeform, applied in a fixed order whatever the order the user set them in:

| Order | Part | What it decides |
|---|---|---|
| 1 | Net | degree, spans, direction, corners: how the Face is described |
| 2 | Softness | how far the net may leave the Face to become fairer, in mm |
| 3 | Joints | per Edge: the continuity, its target, tension and fullness |
| 4 | Entries | the named moves, each driven or typed |
| 5 | Layer | the sum of all strokes |

**3. A target is part of an Edge, not a feature.** To align a sheet with another means that an open Edge gets a target Edge. The condition is evaluated on every regeneration, so a sheet follows the one it is aligned with. The command Align opens a Freeform with the target set.

**4. Measured and shown, not refused.** Position is a matter of validity, but of the Body and not of the net: a Face whose net leaves a shared Edge by more than the Edges there bear (`MAX_LOCAL_TOL`, or a tenth of the length of a shorter one) cannot stay in its Body, so it comes off as a sheet of its own, with the net that was asked for and a warning, and goes back when its net holds again ([freeform.md](freeform.md#6a-a-face-whose-net-does-not-reach-an-edge)). Its gap is shown at the Edge like every other miss. Tangency and curvature are a matter of quality: a miss is measured, reported per Edge and shown at the Edge, and the feature succeeds.

**5. The kernel decides, the view shows.** The UI computes the pull of the pointer along an axis on the screen and nothing else. What a stroke does to the control points, what the layer becomes, what an Edge misses and how far the Face has moved come from the kernel with every preview.

### Why not the alternatives

| Alternative | Why not |
|---|---|
| a feature per stroke | an hour of shaping makes a hundred nodes, none of which means anything; each regenerates the net again |
| a list of strokes in the feature | what the first stage of Freeform does: the list is as meaningless as the nodes, and the page grows by a form per drag |
| no history: the Face is replaced by its result | the shape no longer follows the Face, its neighbours or a variable, and the degree cannot be changed afterwards |
| Align as a feature of its own | two features would each rebuild the net of the same Face, the second on the result of the first |

## The tree

| Situation | What the command Freeform does |
|---|---|
| the Face was never shaped | inserts a Freeform |
| a Freeform before the rollback bar names the Face, or the Face it was cut from | opens that Freeform; the page says so and offers a new step |
| several do | opens the last of them |
| the Freeform is suppressed | inserts a Freeform |
| several Faces are picked and the same Freeform is the last of each | opens it |
| several Faces are picked otherwise | inserts one Freeform of all |

Edit Net opens the same Freeform, also where it is itself selected in the tree, and is offered only where there is one; a double click on the Face does the same. A Freeform before a trim is opened before the trim: the untrimmed master is shaped, and the trim, the fillets and the sheets aligned with it follow.

## The layer

**Rule: the layer is a displacement per control point, in the frame of the base net at that control point (along the first direction, across it, outward normal), in the space of the net it was made on.** So a push follows the Face when an earlier feature turns or moves it. Between spaces it is expressed as every entry: exactly where the current space contains its own, by least squares otherwise.

Strokes are mirrored about the plane the page names, if it names one: a stroke moves the control points whose places mirror its own by the mirrored displacement (case table under [Handles](#handles)). A net that is not symmetric about that plane has no such places, and the stroke fails saying so. An evening out is not mirrored; it is even-handed on a symmetric net by itself.

A stroke is what one drag or one press of a tool did and has not been folded into the layer yet. The kernel reports with every preview the layer that the present layer and the strokes after it add up to; when the pointer is released the UI puts that layer in their place. The reported layer applied alone gives the same net up to rounding, and a layer that no stroke adds to keeps its numbers exactly.

| Entry | What it moves |
|---|---|
| Move | the picked control points by one offset in a frame, with a falloff, mirrored or not |
| Turn, scale | the picked control points together about a centre, in the axes of one frame, with a falloff, mirrored or not |
| Even | the picked control points towards the fairest net that keeps all others, by a share from 0 to 1; only across the surface (height), only within it (flow), or both |
| Layer | every control point by its own displacement |

**The fairest net** is the one with the least sum of the squared second differences of its control points along both directions, taken over the free control points with the others held. For a net of one span that is the measure by which a designer judges a net: rows that run evenly.

## The net

**Alignment of the net.** The rows of a net should follow the shape. Where a Face has four corners the net follows its sides. Where it does not, the user says how:

| Tool | Effect |
|---|---|
| Turn | the first direction moves on to the next side |
| Direction | the first direction runs along a picked Edge |
| Corners | four picked Vertices are the corners; the Edges between two of them are one side |
| Even, flow only | the rows are evened out within the surface, the shape stays |

**Spans by a tolerance or by numbers.** A new Freeform has degree 5 and the fewest spans that keep it within 0.01 mm of the Face ([freeform.md](freeform.md#spans-by-tolerance)), so that the first net lies on its Face with its joints within the limits of a class A surface. The spans follow the Face until it is shaped; from then on that Face keeps them, so that no regeneration takes the layer out of its own space. A user who wants a lighter net than the tolerance allows gives the spans by numbers, and reads at the Edges what they cost.

**Lightest net.** The search above keeps the degree. The tool Lightest net searches the degrees too, for the net with the fewest control points within the tolerance whose held Edges hold, and the UI writes its degree and spans into the feature as numbers. It is a tool and not a mode, since it also chooses the direction. **Add rows** doubles the spans, of a tolerance those it found, and gives them by numbers.

**Softness.** With a softness δ > 0 the base net is not the nearest to the Face but the fairest whose distance from it stays within δ. The distance is measured, not estimated.

## The joints

| Value | Meaning | Range | Default |
|---|---|---|---|
| condition | free, G0 to G3 | | as in Freeform; G1 with a target |
| target | an Edge of another Face, on which this open Edge comes to lie | | none |
| tension | the length of the derivative across the Edge, against the one the Face has | > 0 | 1 |
| fullness | how far the third row slides along the derivative across, in arms: the distance of the first two rows | | 0 |

Tension and fullness leave G1 to G3 exact: both move the rows within what the condition leaves free. They change the target of the Edge and not the space of the strokes, so what [freeform.md](freeform.md) says about the bound control points stays true. A drag of a bound row sets them: the second row the tension, the third the fullness.

**Order of the work.** The base net is fitted with the joints that have neither target, tension nor fullness; then the rows of those that have are set, the control points further in stay, and `blend` further rows follow by a share that falls off evenly.

| Case | Result |
|---|---|
| target of an open Edge | the Edge becomes a curve on the new Surface; the distance to the target is reported |
| the target is longer than the Edge | the Edge covers the part between the points nearest to its ends |
| the target runs against the Edge | the sense whose ends lie nearer |
| two sides with targets meet at a corner | position is met by both where the targets meet; a derivative both ask for belongs to the lower order, then to the earlier side |
| target of a shared Edge | refused |
| the target lies on the same Face | refused |

## Handles

The net and the cage of a SubD are worked on alike. What is seen is dragged itself; the page is for numbers.

| Gesture | On a Freeform net | On a SubD cage |
|---|---|---|
| drag a point | as the axes say (table below); with those of the Face along its normal | along the mean normal of what is dragged |
| click a line, or an Edge | picks the row | picks the Edge |
| draw a box | from beside the net | from beside the cage |
| drag an arrow or a square | along the axes the page chooses | the same |
| drag an arc | turns what is picked about the axis | the same |
| drag the box of an axis | scales along that axis | the same |
| drag the box beside the centre | scales along all axes alike | the same |
| `Alt`+click a point | turns and scales about that point; again: about the middle | |
| drag a diamond (a bound point) | sets the tension or the fullness of its Edge | |
| hold Shift | ten times finer, without a jump | the same |
| type a number after a drag | makes the length, the angle or the factor exactly that | the same |
| falloff, softness | how many rows follow | how many rings, or what length, follow |
| hold `B` | the Faces before this feature | the cage before the last change |
| `Ctrl+Z`, `Ctrl+Y` | one stroke, while the page is open | one edit |
| Escape | lets the picked points go, then leaves | the same |

**One set of handles.** The arrows, squares, arcs and boxes, how a drag of one is read on the screen and the number that can be typed for it are one implementation (`handle-drag.ts`, `manipulator.ts`) for the net, the cage and the features with a motion. What differs is what the read motion becomes: an operation on the cage, a stroke on the net, a number of a feature.

**What the UI says and what the kernel decides.** The UI says which control points are picked, the axes, the centre and one amount: an offset, an angle or a factor. The kernel finds the centre and the axes, carries the falloff, mirrors, leaves out what an Edge binds, and sums the stroke into the layer.

**A turn and a scaling are one kind of stroke, a move is another.** A move takes every control point along the axes of its own place, so it has no centre, and it is the same as a named move. A turn and a scaling are one affine map of space, so they need one centre and the axes of one place. In the axes of the Face or of the rows, which differ from one control point to the next, those at the picked control point nearest the middle count (of equally near ones the first in the order of the net). There the handles stand as well.

**Axes.**

| Axes | First, second, third | Dragging the point itself |
|---|---|---|
| Surface | along U, across it in the tangent plane, the outward normal of the base net, at each control point | along the normal |
| Rows | along the row of U, along the row of V, the outward normal, at each control point | along the row, where at least two are picked and all lie in it; otherwise in the plane of the two rows |
| World | X, Y, Z | in the plane of two axes that the view sees broadest |
| View | to the right, up, towards the viewer, as the view stood when the drag began | in the plane of the view |

Where the arrow or the plane named is seen on end or on edge, the point moves in the plane that the view sees broadest.

**Along the row** means along the control polygon and not along U or V of the surface: the user sees the polygon, and on a strongly curved net the two differ. Both rows through a control point have an arrow, so it need not be asked which row is meant.

| Place in the row | Direction |
|---|---|
| inside | from the neighbour before to the neighbour after |
| the end of a row | from or to its one neighbour |
| a corner of the net | the end of both rows, each to its one neighbour |
| several rows picked | each control point along its own row |
| the neighbours lie at one place | that of the Face: along U, or across it |

The two directions need not stand at right angles.

**Centre.**

| Choice | Point |
|---|---|
| Middle (default) | the mean of the picked control points |
| First point, last point | the picked control point that comes first or last in the order of the net: the ends of a picked row |
| a point clicked with `Alt` | that control point, picked or not, bound or not; until something else is picked |

**Turning and scaling.**

| Case | Result |
|---|---|
| scale along one axis by f | the part along the axis of the way from the centre is multiplied by f, what stands at right angles to it stays |
| f = 0 along one axis | the picked control points lie in the plane through the centre at right angles to the axis: a row or a field is flattened. Wanted; refused only where the net folds. A drag reaches it when the box comes to the centre or goes past it |
| f = 0 along all axes | all would fall onto one point, which no shape needs: a drag stops at a hundredth, and 0 cannot be typed. Where the net folds on the way, the stroke is taken back with the reason |
| f < 0 | refused; mirroring is not scaling |
| falloff | a control point with the weight w turns by w times the angle and is scaled by 1 + w·(f − 1), with the weights of a move |
| one control point picked, about itself, no other following | nothing would move: no arcs and boxes are shown. About another centre, or with a falloff of 1 or more, they are |
| a bound control point | stays; it counts for the middle and may be the centre. The page says what share of the last drag was kept where that is not all of it |
| a drag that ends at 0, 0° or factor 1 | no stroke |

**Symmetry.** A stroke is mirrored about the plane the page names. A control point that the picks reach on both sides takes the displacement of the nearer pick; at equal distance the mean of both, so that one on the plane stays on it. A field picked on both sides therefore moves as far as the drag says and not twice as far. Named moves keep adding their mirror image, as their numbers are stored that way.

**Steps.** A drag goes in round steps: lengths in steps that suit the zoom, angles in 0.1°, factors in 0.01; with Shift a tenth of each. A typed number is taken as it is.

## Patches

A fill of four sides with a **chosen net** (degree and spans, at least 1 each) is the light patch of class A work: its rows meet the conditions of its sides as far as the net allows, its other control points lie nearest to the fill without a chosen net (the fairest one, or a light net that is at most 1 % less fair and wins only where no net is chosen), and what it misses is reported. It is a choice of meowNURBS ([meownurbs.md](meownurbs.md)) and not a feature of its own: the boundary, its conditions and its names are the same.

| Case | Result |
|---|---|
| the boundary has four Vertices | they are the corners |
| it has more, four of them clear corners | these; pieces that join smoothly form one side |
| otherwise | fails with `NoSides` |
| the net stays farther from a piece than a tolerance may bridge | fails with the piece and the gap |
| the net meets a piece, but misses its G1 to G3 | succeeds with a warning that names the piece, the order and the miss |

The first direction runs along the first piece of the boundary.

## Judging

| Display | Settings |
|---|---|
| Zebra | the stripes stand in the world and slide over the Face when the view turns, or stand with the view, or are isophotes of a light; crisp at every zoom |
| Contours | lines of equal height along an axis: X, Y or Z of the world, the normal of a picked plane or Face, a picked Edge, or the view; distance, offset, every n-th line stronger, width and colours |
| Sides | the front and the back of every Face in two colours |
| Deviation | the distance of the shaped Face from the one before: the largest as a number, and needles from the old Face towards the new one, lengthened by a factor that is shown |
| Continuity | also between open Edges of different sheets that lie along each other |

Zebra, Contours and Sides colour every pixel from the shown mesh, its normals and its sags; the kernel is not asked again when the view or a setting changes. They stay on while a feature page is open and follow its preview.

**Zebra.** A stripe holds the directions of about the same angle to an axis. The direction is the line of sight mirrored at the Face; for isophotes it is the normal, and the axis is the light. The view is a parallel projection, so a plane mirrors one direction and shows one tone.

| Stripes stand | Axis |
|---|---|
| in the world | leaned by about 25° from Z towards Y, turned: X |
| with the view | up in the view, turned: to the right |
| on the model (isophotes) | the light |

The edge of a stripe is averaged over the pixel exactly (box filter whose width is the screen derivative), so that it is one pixel wide at every zoom and stripes finer than the pixels become grey instead of flickering.

**Contours.** The height is taken on the curved Surface (triangle plus sag), its change per pixel from the normal.

| Where | Line |
|---|---|
| in general | its width in pixels; a stronger line twice that |
| lines closer than twice their width | thinner, so that the lines cover at most half of the Face |
| summit, pit or ridge at the height of a line | at most twice its width |
| the height changes by less per pixel than its rounding allows (plane perpendicular to the direction) | none; a band takes the side above |

The distance is the smallest of 1, 2 and 5 times a power of ten that lays about 24 lines or fewer over the height of the model; along the view, and for a model flat along the direction, over its diagonal. It and the colours of the bands are measured on the model without the open preview, so that they stand still during a drag. The ink is the dark or the light one, whichever has the higher contrast to the colour under it.

**Meshes.** A contour line moves on the screen by the error of the height divided by the slope: on nearly flat places half a pixel of chord, which no shading shows, bends it visibly. While Zebra or Contours is on, the views and previews are therefore asked for with a quarter of the chord.

**Continuity between sheets.** An open Edge lies along another one where nine probes of it, its ends among them, are within a hundredth of its length from the other. It is then judged like the Edge of two Faces, each sample against the nearest point of the other; G0 is the distance between the sheets.

| Case | Result |
|---|---|
| both Edges lie along each other | the check of the whole part lists the first one; a picked Edge is judged itself |
| the other Edge is longer | only the shorter one lies along the longer |
| several Edges are that near | the one whose largest distance is the least |
| the Edges belong to the same Face | not joined |
| the Faces meet at more than 10° everywhere | left out of the check of the whole part, as a sharp Edge is |

## What changes in Freeform

1. Edits on several Faces are allowed: an entry names its Face.
2. The target of a held Edge no longer always keeps the length of the derivative across: tension scales it.
3. A net that does not reach a shared Edge no longer fails the feature: the Face comes off its Body (principle 4).

## State of the implementation

| Part | Where |
|---|---|
| layer, strokes, evening out, mirror | `freeform_edits.rs` and `fair_net.rs` in `pm-geometric-algorithms` |
| softness, deviation, needles | `freeform.rs` and `freeform_deviation.rs` there |
| joints with target, tension, fullness; corners; the lightest net | `freeform.rs` in `pm-operations` |
| the chosen net of a fill | `meownurbs.rs` in `pm-operations`, on the same functions |
| open Edges judged against each other | `continuity.rs` in `pm-analysis` |
| a Face cut along a line of its Surface | `parameter_cut.rs` in `pm-operations`, as a second way of Split Line ([surface-features.md](surface-features.md#split-line-along-a-line-of-the-surface)) |
| sheets that cut each other, and the join of what stays | `mutual_trim.rs` there, Mutual Trim ([surface-features.md](surface-features.md#mutual-trim)) |
| solids from the regions that sheets enclose | `enclosed.rs` there, Enclose ([surface-features.md](surface-features.md#enclose)) |
| the page, the handles in the view, Align, Edit Net | `freeform-feature.tsx`, `freeform.ts`, `modes/freeform-nets.ts` in the UI |
| a turn and a scaling with a weight | `motion.rs` in `pm-geometry`, for the net and the cage |
| the handles of a net and of a cage | `modes/manipulator.ts` in the UI: where they stand, are drawn and are hit; `modes/handle-drag.ts`: what a drag of one means and its number; `modes/handle-value.ts`: the value typed after it |
| Zebra, Contours, Sides | `render/face-analysis.ts` and `render/shaders/analysis.ts` in the viewer |
| undo and redo of an open page | the store (`draftHistory`) and `modes/history.ts` |

Limits, each a point of its own:

- **The deviation** is measured over the whole square of the net. On a rectangular net under a trimmed Face it counts places outside the trims.
- **The lightest net** is sought for one Face at a time.
- **An open Edge held to the Face before** (G0 to G3 without a target) is not measured against it; only shared Edges and those with a target report a miss.
- **Turn, Direction and Corners** are not offered once the net is shaped by hand: they would carry the layer to other places of the Face.
- **A target needs a Face**: a construction Curve or a curve of a sketch is refused.
- **The memo of the prepared fit** ([freeform.md](freeform.md)) is not built: every step of a drag fits the base again.

## Links

[README.md](../README.md), [freeform.md](freeform.md) (the net, the held Edges, the base fit), [meownurbs.md](meownurbs.md) (the fill), [subd.md](subd.md) (the cage and its handles), [surface-features.md](surface-features.md) (trimming and joining sheets), [features.md](features.md) (the list of the features).
