# The cage in the view

The mode of a SubD edits a control cage, and its surface is the result. This document specifies what the viewer shows of both, how the elements of the cage are marked, and what the pointer and a rectangle find. It is the viewer's part of the plan in [subd.md](../subd.md) (the UI, the cage layer of the viewer); the data the viewer takes are the types `CageData`, `CageChanges` and `SubdSurfaceMesh` of its public interface.

## Rule

**The cage is drawn as lines and dots over the visible surface: what the surface hides is shown faint, and a hidden element is not taken.**

The terms of the rule:

- **Visible surface:** the faces of the cage in the display `box`, the pieces of the surface of the cage in `both` and `smooth`. It is what is drawn shaded and what hides.
- **Lines and dots:** an edge is a line segment, a vertex a dot with a ring for each of its tags. Both carry their own colour and width from their kind and tags; only emphasis (hover, selection) replaces them by the colours and widths of emphasis, which are those of the model.
- **Faint:** drawn over everything first, with a share of the opacity and of the width (those of the marks of the analyses behind faces), then in full where nothing lies in front.
- **Taken:** found by the pointer (`pickCage`, what is seen) or by a rectangle (`pickCageBox`, everything inside it, seen or not).

## The displays

| Display  | Faces of the cage                                                  | Surface                      | Lines and dots                  | An emphasized face                           |
| -------- | ------------------------------------------------------------------ | ---------------------------- | ------------------------------- | -------------------------------------------- |
| `box`    | shaded flat as faces of the model, each triangle by its own normal | not drawn                    | drawn, faint behind the faces   | tinted by the shading, as faces of the model |
| `both`   | not drawn                                                          | shaded as faces of the model | drawn, faint behind the surface | filled translucent over the surface          |
| `smooth` | not drawn                                                          | shaded as faces of the model | only where emphasized           | filled translucent over the surface          |

The faces of the cage that are not drawn are still picked (see below). A frame in the display style wireframe draws neither faces nor surface; the lines and dots are then drawn once, over everything.

The surface is shaded by the same passes as the faces of the model (shadow, ambient occlusion, looks, section caps), in the default look of solids; a cage with a boundary edge is a sheet (no caps). The zebra stripes, the contour lines, the sides and the draft analysis colour it by the normals of its mesh; those of the surface, which the faces of the model have for stripes and draft ([surface-maps.md](../surface-maps.md)), it does not have. A curvature map and a strain tint need values per point that the surface does not have, so it keeps its look under them. The pieces of the surface do not take part in the stripes of faces that lie on each other, and the shadow and occlusion of a set of faces (the model's, the cage's, the surface's) are computed for that set alone.

## Marks

| Element                       | Mark                                                                                                           |
| ----------------------------- | -------------------------------------------------------------------------------------------------------------- |
| smooth edge                   | slate blue, thin                                                                                               |
| semi-sharp edge               | mixed from the slate blue (sharpness 0) to orange (sharpness 1), its width from thin to strong                 |
| crease                        | magenta, strong                                                                                                |
| boundary edge                 | teal, strong                                                                                                   |
| plain vertex                  | a small dark dot                                                                                               |
| vertex on a plane of symmetry | a blue ring around the dot                                                                                     |
| corner vertex                 | a magenta ring around the dot                                                                                  |
| frozen vertex                 | a grey ring around the dot                                                                                     |
| image of a symmetry           | its opacity is a third (lines, dots, rings); an image face is faded as a face of the model is                  |
| moves with the selection      | the colour of the dot and of the edges at it mixed towards that of the selection, both wider, by its influence |
| hovered or selected           | the colour of hover or selection, wider than any plain line; a vertex a larger single dot                      |

A vertex with several tags shows each: every tag draws its own ring, the larger the further out (on plane, corner, frozen, from the outside in), so that none hides another. Which mark an element gets does not depend on an order in the code: each tag has its own record, and the sizes decide what lies over what.

**Influence:** `updateCage` takes for every vertex how much it takes part in the next move of the selection, from 0 to 1 (the shares of a soft selection, which the kernel computes). The dot is mixed by it from its own colour and size to those of a vertex that moves whole, an edge by the mean of its two ends. What is emphasized shows its emphasis instead. A cage just set has no influence; the shares are data like the positions, so a change writes the records of the vertices whose share changed and of the edges at them. In the display `smooth`, where lines and dots show only emphasized, the influence is not seen.

## What the pointer finds

`pickCage` takes, among the kinds asked, in this order:

1. The nearest vertex within the pick radius of a vertex.
2. The nearest edge within the pick radius of an edge, with the point of the edge nearest to the pointer.
3. A face.

Two candidates whose distances on the screen differ by less than `PICK_TIE_PIXELS` count as equal, and the one nearer to the viewer wins (the images of two points on one line of sight, as in a view along an axis, differ by rounding only).

A vertex or an edge is taken only where it is visible: nothing of the visible surface lies in front of its point by more than the tolerance of the occlusion (a few pixels of depth, as for the edges of the model), and the section does not cut it away. A cap of a section hides at its plane.

| Display  | The face found                                                                             | What hides vertices and edges |
| -------- | ------------------------------------------------------------------------------------------ | ----------------------------- |
| `box`    | the face of the cage the ray meets first                                                   | the faces of the cage         |
| `both`   | the face of the cage the ray meets first, drawn or not                                     | the surface                   |
| `smooth` | the cage face of the triangle of the surface the ray meets first (`cageFaces` of the mesh) | the surface                   |

In `smooth` the caller gives the positions of the cage's vertices as the limit positions on the surface; vertices and edges are taken where they are given.

## What a rectangle finds

`pickCageBox` takes the vertices whose positions lie in the rectangle, and the edges and faces all of whose vertices do, of the kinds asked. The rule is the same in every display and in a wireframe: nothing hides an element from a rectangle. The faces of the cage in `box` and the surface in `both` and `smooth` are treated as not there, so that the rectangle takes what lies behind them as it takes what lies in front (the click is the other rule: it takes what is seen, above). A section is the one thing that removes an element from the rectangle: what it cuts away is not shown, so it is not taken, an edge by its middle and a face by the mean of its corners.

## Emphasis

`setCageEmphasis` takes the ids of the selected and of the hovered elements of each kind. An element in both is hovered. An id that is no element of the cage is ignored, also when a cage that has it is set later. Emphasis is a state per element (a slot of a texture of states), so a change writes the rows of the states it touches and no vertex data.

## Frames

**The viewer draws at most once per animation frame, only when something the frame shows has changed, and only while the GPU is not two frames behind.**

The terms of the rule:

- **Change:** anything that alters the pixels of the model canvas or the overlay: the model's views, the cage and its surface (`setCage`, `updateCage`, `setSubdSurface`, `updateSubdSurface`, the display), the emphasis and hover of every kind, the camera, a section, an analysis, the lighting, an explicit `requestRender`. A change writes its data into the CPU and GPU copies at once (partial writes, see Costs) and only marks the view as needing a draw; it never draws.
- **Frame:** one callback of `requestAnimationFrame`. A change asks for a frame unless one is asked for already, so any number of changes before it are drawn by one draw. A resize is the exception: the browser clears a resized drawing buffer, so it draws at once.
- **GPU in flight:** the viewer gives the GPU at most `FRAMES_IN_FLIGHT` drawn frames it has not finished (each draw ends with a fence; the next frame asks which have passed). A frame that finds the GPU behind keeps the view marked and draws nothing; it asks again in the next frame, and the changes that come meanwhile share the one draw that follows, which shows the latest state. A resize draws whatever the GPU has not finished. What the viewer tells the UI of the camera (the size of a pixel on the model, by which the UI sizes and hits handles) follows every animation frame that was asked for, drawn or not, so that a hit test never uses a camera the draws lag behind.
- **Waiting:** programs are compiled in the background and a draw falls back to plainer passes for those not yet done; swatches of looks wait for their programs and their pixels. A frame in which only something waits does not draw: it asks the programs whether they are done (`Renderer.advance`) and renders the swatches. It draws only if a program a draw fell back from has become ready, because then the frame shown differs from what a draw would show now. While anything waits the viewer asks for the next frame.

A frame in which nothing changed and nothing was delivered draws nothing, and the canvas keeps what it shows. The commands of a draw are executed by the browser's GPU process after the page's frame has returned, so a page that issues a draw at every animation frame is not slowed down by a GPU that is slow (software rendering, or a first use of a program that the driver compiles lazily): it only queues more work behind the slow one, and what it shows arrives that much later. The fence rule keeps that queue at two frames.

## Costs

For a cage of V vertices, E edges, F faces with T triangles and a surface of S triangles:

| What              | Memory on the GPU                                                  | What a change of positions writes                                          |
| ----------------- | ------------------------------------------------------------------ | -------------------------------------------------------------------------- |
| edges             | 52 bytes per edge (one segment with its colour and width)          | the records of the edges at the moved vertices                             |
| vertices          | 208 bytes per vertex (four dots: the three rings and the dot)      | the records of the moved vertices                                          |
| faces of the cage | 84 bytes per triangle (three corners of position, normal and slot) | the triangles of the faces at the moved vertices                           |
| states            | 8 bytes per vertex, edge and face                                  | the rows of the slots whose emphasis changed                               |
| surface           | 72 bytes per triangle (three corners of position and normal)       | the pieces that changed, in place when they keep their number of triangles |

A cage of 2 · 10⁴ edges takes about 5 MB; a surface of 2 · 10⁶ triangles about 144 MB. The pieces of the surface lie in one buffer, one after another; a piece that changes its size is appended and its old range zeroed, and the buffer is packed when holes take more than half of what a draw goes over. A frame that draws makes no buffer and writes nothing; it draws the faces in one call per set and the edges and dots in two calls each.

Picking runs on the CPU over the arrays the viewer holds: O(V + E) for vertices and edges, and for a face the triangles of the pieces whose boxes the ray passes.

## Limits

- **Wireframe:** neither faces nor surface are drawn, and nothing hides: every vertex and edge is seen and taken by the pointer. A face is still found by the ray.
- **Faces that lie on each other:** a face of the cage and a piece of the surface never meet in a frame (one display shows one of them); the surface does not take part in the stripes of the faces of the model.

## Where it is in the code

- `scene/cage-model.ts`: the cage as held (copies, triangles of the faces, neighbours, lookup by id, the changes and the elements they touch).
- `scene/subd-surface.ts`: the pieces of the surface, checked, with their boxes.
- `scene/cage-scene.ts`: the cage, the surface and the display, for the camera's extent.
- `render/cage-records.ts`: the records of edges, dots and face corners, and the marks (`CAGE_VERTEX_MARKS` in the palette).
- `render/cage-buffers.ts`: the GPU copy, partial writes, emphasis states, the choice of what is shaded.
- `render/triangle-pool.ts`: the pool of meshes.
- `render/shaders/line.ts`: the line program with the style of a segment's own (`STYLED_LINE_VERTEX`).
- `render/renderer.ts`: the passes (`drawFaceSet`, `drawCage`) and `advance`, which polls the programs and the swatches without drawing.
- `render/gl/program.ts`: the programs compiled in the background; `ProgramCache.poll` tells when a program a draw fell back from became ready.
- `viewer.ts`: the rule of the frames (`requestRender`, `advanceFrame`).
- `pick/cage-picking.ts`: `pickCage` and `pickCageBox`.
- `math/polygon.ts`: the triangles of a polygon.

## Constants

| Name                                                                        | Meaning                                                                                                                            |
| --------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------- |
| `CAGE_VERTEX_PICK_RADIUS`, `CAGE_EDGE_PICK_RADIUS`                          | the radii of vertices and edges, those of the points and edges of the model                                                        |
| `PICK_TIE_PIXELS`                                                           | below it two distances on the screen are equal: 0.01 px, far below what a hand shows and above the rounding of one line of sight   |
| `CAGE_INFLUENCE`, `CAGE_INFLUENCED_EDGE_WIDTH`, `CAGE_INFLUENCED_DOT_WIDTH` | the colour and the sizes of what moves with the selection whole: the colour of the selection, narrower than a selected edge or dot |
| `CAGE_IMAGE_OPACITY`                                                        | the share of the opacity of an image of a symmetry: a third, so that it recedes and is still found                                 |
| `CAGE_DOT_WIDTH`, `CAGE_MARK_RING`                                          | the dot of a vertex and how far each ring reaches beyond the next smaller one                                                      |
| `CAGE_DOT_EMPHASIZED_WIDTH`                                                 | the emphasized dot: twice the pick radius of a vertex                                                                              |
| `CAGE_EDGE_WIDTH`, `CAGE_STRONG_EDGE_WIDTH`, `CAGE_EMPHASIZED_EDGE_WIDTH`   | thin, strong and emphasized edges, each wider than the one before                                                                  |
| `MARK_BEHIND_OPACITY`, `MARK_BEHIND_WIDTH_SHARE`                            | the faint lines behind the visible surface, as the marks of the analyses behind faces                                              |
