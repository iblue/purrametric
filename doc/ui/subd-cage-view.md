# The cage in the view

The mode of a SubD edits a control cage, and its surface is the result. This document specifies what the viewer shows of both, how the elements of the cage are marked, and what the pointer and a rectangle find. It is the viewer's part of the plan in [subd.md](../subd.md) (the UI, the cage layer of the viewer); the data the viewer takes are the types `CageData`, `CageChanges` and `SubdSurfaceMesh` of its public interface.

## Rule

**The cage is drawn as lines and dots over the visible surface: what the surface hides is shown faint, and a hidden element is not taken.**

The terms of the rule:

- **Visible surface:** the faces of the cage in the display `box`, the pieces of the surface of the cage in `both` and `smooth`. It is what is drawn shaded and what hides.
- **Lines and dots:** an edge is a line segment, a vertex a dot with a ring for each of its tags. Both carry their own colour and width from their kind and tags; only emphasis (hover, selection) replaces them by the colours and widths of emphasis, which are those of the model.
- **Faint:** drawn over everything first, with a share of the opacity and of the width (those of the marks of the analyses behind faces), then in full where nothing lies in front.
- **Taken:** found by the pointer (`pickCage`) or by a rectangle (`pickCageBox` with `visibleOnly`).

## The displays

| Display  | Faces of the cage                                                  | Surface                      | Lines and dots                  | An emphasized face                           |
| -------- | ------------------------------------------------------------------ | ---------------------------- | ------------------------------- | -------------------------------------------- |
| `box`    | shaded flat as faces of the model, each triangle by its own normal | not drawn                    | drawn, faint behind the faces   | tinted by the shading, as faces of the model |
| `both`   | not drawn                                                          | shaded as faces of the model | drawn, faint behind the surface | filled translucent over the surface          |
| `smooth` | not drawn                                                          | shaded as faces of the model | only where emphasized           | filled translucent over the surface          |

The faces of the cage that are not drawn are still picked (see below). A frame in the display style wireframe draws neither faces nor surface; the lines and dots are then drawn once, over everything.

The surface is shaded by the same passes as the faces of the model (shadow, ambient occlusion, looks, section caps), in the default look of solids; a cage with a boundary edge is a sheet (no caps). The zebra and draft analyses colour it as they colour the faces of the model. A curvature map and a strain tint need values per point that the surface does not have, so it keeps its look under them. The pieces of the surface do not take part in the stripes of faces that lie on each other, and the shadow and occlusion of a set of faces (the model's, the cage's, the surface's) are computed for that set alone.

## Marks

| Element                       | Mark                                                                                           |
| ----------------------------- | ---------------------------------------------------------------------------------------------- |
| smooth edge                   | slate blue, thin                                                                               |
| semi-sharp edge               | mixed from the slate blue (sharpness 0) to orange (sharpness 1), its width from thin to strong |
| crease                        | magenta, strong                                                                                |
| boundary edge                 | teal, strong                                                                                   |
| plain vertex                  | a small dark dot                                                                               |
| vertex on a plane of symmetry | a blue ring around the dot                                                                     |
| corner vertex                 | a magenta ring around the dot                                                                  |
| frozen vertex                 | a grey ring around the dot                                                                     |
| image of a symmetry           | its opacity is a third (lines, dots, rings); an image face is faded as a face of the model is  |
| hovered or selected           | the colour of hover or selection, wider than any plain line; a vertex a larger single dot      |

A vertex with several tags shows each: every tag draws its own ring, the larger the further out (on plane, corner, frozen, from the outside in), so that none hides another. Which mark an element gets does not depend on an order in the code: each tag has its own record, and the sizes decide what lies over what.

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

`pickCageBox` takes the vertices whose positions lie in the rectangle, and the edges and faces all of whose vertices do. With `visibleOnly` the visible surface is drawn into a depth raster of the rectangle (see `DepthRaster`), and an element is taken if it is visible there: a vertex by its position, an edge by its middle, a face by the mean of its corners.

## Emphasis

`setCageEmphasis` takes the ids of the selected and of the hovered elements of each kind. An element in both is hovered. An id that is no element of the cage is ignored, also when a cage that has it is set later. Emphasis is a state per element (a slot of a texture of states), so a change writes the rows of the states it touches and no vertex data.

## Costs

For a cage of V vertices, E edges, F faces with T triangles and a surface of S triangles:

| What              | Memory on the GPU                                                  | What a change of positions writes                                          |
| ----------------- | ------------------------------------------------------------------ | -------------------------------------------------------------------------- |
| edges             | 52 bytes per edge (one segment with its colour and width)          | the records of the edges at the moved vertices                             |
| vertices          | 208 bytes per vertex (four dots: the three rings and the dot)      | the records of the moved vertices                                          |
| faces of the cage | 84 bytes per triangle (three corners of position, normal and slot) | the triangles of the faces at the moved vertices                           |
| states            | 8 bytes per vertex, edge and face                                  | the rows of the slots whose emphasis changed                               |
| surface           | 72 bytes per triangle (three corners of position and normal)       | the pieces that changed, in place when they keep their number of triangles |

A cage of 2 · 10⁴ edges takes about 5 MB; a surface of 2 · 10⁶ triangles about 144 MB. The pieces of the surface lie in one buffer, one after another; a piece that changes its size is appended and its old range zeroed, and the buffer is packed when holes take more than half of what a draw goes over. A frame makes no buffer and writes nothing; it draws the faces in one call per set and the edges and dots in two calls each.

Picking runs on the CPU over the arrays the viewer holds: O(V + E) for vertices and edges, and for a face the triangles of the pieces whose boxes the ray passes.

## Limits

- **Hidden test of a rectangle:** the depth of the raster is read at the centre of the pixel of an element. An element on the silhouette of what hides it, or on a line of sight with it, may be taken as visible or hidden.
- **Section:** a triangle of the surface with at least one corner on the kept side is drawn into the raster whole.
- **Wireframe:** neither faces nor surface are drawn, and nothing hides: every vertex and edge is seen and taken, and a rectangle with `visibleOnly` takes all in it. A face is still found by the ray.
- **Faces that lie on each other:** a face of the cage and a piece of the surface never meet in a frame (one display shows one of them); the surface does not take part in the stripes of the faces of the model.

## Where it is in the code

- `scene/cage-model.ts`: the cage as held (copies, triangles of the faces, neighbours, lookup by id, the changes and the elements they touch).
- `scene/subd-surface.ts`: the pieces of the surface, checked, with their boxes.
- `scene/cage-scene.ts`: the cage, the surface and the display, for the camera's extent.
- `render/cage-records.ts`: the records of edges, dots and face corners, and the marks (`CAGE_VERTEX_MARKS` in the palette).
- `render/cage-buffers.ts`: the GPU copy, partial writes, emphasis states, the choice of what is shaded.
- `render/triangle-pool.ts`: the pool of meshes.
- `render/shaders/line.ts`: the line program with the style of a segment's own (`STYLED_LINE_VERTEX`).
- `render/renderer.ts`: the passes (`drawFaceSet`, `drawCage`).
- `pick/cage-picking.ts`: `pickCage` and `pickCageBox`.
- `math/polygon.ts`, `math/depth-raster.ts`: the triangles of a polygon and the depth raster.

## Constants

| Name                                                                      | Meaning                                                                                                                          |
| ------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------- |
| `CAGE_VERTEX_PICK_RADIUS`, `CAGE_EDGE_PICK_RADIUS`                        | the radii of vertices and edges, those of the points and edges of the model                                                      |
| `PICK_TIE_PIXELS`                                                         | below it two distances on the screen are equal: 0.01 px, far below what a hand shows and above the rounding of one line of sight |
| `CAGE_IMAGE_OPACITY`                                                      | the share of the opacity of an image of a symmetry: a third, so that it recedes and is still found                               |
| `CAGE_DOT_WIDTH`, `CAGE_MARK_RING`                                        | the dot of a vertex and how far each ring reaches beyond the next smaller one                                                    |
| `CAGE_DOT_EMPHASIZED_WIDTH`                                               | the emphasized dot: twice the pick radius of a vertex                                                                            |
| `CAGE_EDGE_WIDTH`, `CAGE_STRONG_EDGE_WIDTH`, `CAGE_EMPHASIZED_EDGE_WIDTH` | thin, strong and emphasized edges, each wider than the one before                                                                |
| `MARK_BEHIND_OPACITY`, `MARK_BEHIND_WIDTH_SHARE`                          | the faint lines behind the visible surface, as the marks of the analyses behind faces                                            |
