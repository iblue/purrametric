# X-Ray

X-Ray (tab `Evaluate`) shows what the kernel holds about one selected Face, Edge or Vertex: in the panel as readable sections, in the 3D view as the net of control points and the mesh. It is a tool for judging Surfaces, class A ones first: by the degree, the spans, the knots and the control points of a patch, and by how it joins its neighbours.

## Principle

1. **What is there, not what could be computed.** X-Ray describes the geometry in the form the kernel holds it. Nothing is converted silently: a Cylinder is a Cylinder, not a rational patch, and an offset of a NURBS Surface is an Offset with a base, not a net. A kind without control points says so by its name.
2. **The kernel sends data, the UI words.** The answer is typed: codes and numbers, with the objects by their names. Every label comes from the i18n. The raw text of the kernel (`Inspect`) stays with the inspector of the tab `Debug` and with the bug reports.
3. **The important first.** The Surface or Curve with the numbers that define it, then its control points and knots, then how it is bounded and joined, then tolerances, the mesh last. Every section folds.
4. **Rounded to read, exact to copy.** Numbers are shown with the units and decimals of the other tools of the tab; copying a section or everything gives every number in full precision.
5. **Large objects cost what they show.** The control points travel as a buffer of `f64`, the list draws only the visible rows, the triangles are sent only while the mesh is switched on, and the area comes as a request of its own so that it never holds up the rest.

## What is shown

### Surface of a Face

| Kind                      | Numbers                                                                                                                                                                                                  | Control points |
| ------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | -------------- |
| Plane                     | origin, normal                                                                                                                                                                                           | none           |
| Cylinder                  | origin, axis, radius                                                                                                                                                                                     | none           |
| Cone                      | apex, axis, half angle, radius at the origin                                                                                                                                                             | none           |
| Sphere                    | center, radius                                                                                                                                                                                           | none           |
| Torus                     | center, axis, major and minor radius                                                                                                                                                                     | none           |
| NURBS                     | per direction U and V: degree, spans, number of control points, open, closed or periodic, range, knots with multiplicity and the continuity there; rational or not                                       | the net        |
| Extrusion                 | direction, profile (as a Curve)                                                                                                                                                                          | none           |
| Fillet, chamfer (`Blend`) | kind of the section; radius or width, from the smallest to the largest where it varies; rho of a conic; share of the transitions and G2 or G3 of a curvature-continuous one; both distances of a chamfer | none           |
| Sweep                     | profile and path (as Curves), twist                                                                                                                                                                      | none           |
| Loft                      | number of sections                                                                                                                                                                                       | none           |
| Loft with guides          | number of sections and of guides                                                                                                                                                                         | none           |
| Offset                    | distance, base (as a Surface)                                                                                                                                                                            | none           |

A Surface or Curve within another one (the profile of an extrusion, the base of an offset) is described by the same rules, without its control points: they are not those of the Face.

**Closed** means that the first and the last row of control points are the same points, **periodic** that the knots repeat: only then does the Surface run on across the seam with the continuity of its knots.

The continuity at an inner knot is C(p − m) for the degree p and the multiplicity m: that of the B-splines, which the Surface has at least.

### Face

| Section        | Content                                                                                                                                                                            |
| -------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Surface        | the table above; for a NURBS Surface whether the Face is the whole patch, trimmed out of it, or reaches beyond it onto its extension; the side of the Surface that points outwards |
| Control points | the list, if there is a net                                                                                                                                                        |
| Knots          | of a NURBS Surface or Curve, or of the splines a Surface is made from: every knot with its multiplicity above 1 and the continuity there                                           |
| Topology       | Body and its kind; area; loops with their Edges, per Edge the neighbouring Face and the joint                                                                                      |
| Accuracy       | the largest tolerance of its Edges                                                                                                                                                 |
| Mesh           | chord and angle, points, points on the boundary, triangles, complete or not                                                                                                        |

The joint at an Edge is what the kernel holds without measuring: **open** (no neighbour), **sharp** or **smooth** (tangent within the tolerances). How smooth, G1 to G3, is measured by the command Continuity.

The Face is the whole patch where each of its Edges runs along a side of the rectangle of the knots within the tolerance of the Edge.

### Edge

| Section        | Content                                                                                                                                                                                                                                              |
| -------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Curve          | line: origin, direction; circle: center, axis, radius; ellipse: center, axis, both radii; NURBS: degree, spans, control points, open, closed or periodic, rational or not; Curve on a Surface: kind of the Surface; for all the range and the length |
| Control points | the list, if the Curve is a NURBS                                                                                                                                                                                                                    |
| Knots          | of a NURBS Surface or Curve, or of the splines a Surface is made from: every knot with its multiplicity above 1 and the continuity there                                                                                                             |
| Topology       | the Faces beside it, smooth or not, the Vertices or that it is a ring                                                                                                                                                                                |
| Accuracy       | the tolerance, and whether it is the Edge's own or the resolution of the kernel                                                                                                                                                                      |
| Mesh           | chord and angle, number of samples                                                                                                                                                                                                                   |

The control polygon is that of the whole Curve; the Edge may be a piece of it.

### Vertex

Position; tolerance and whether it is its own; Edges and Faces.

## In the 3D view

Two switches at the top of the panel, both kept over a reload:

- **Control points** (on by default): the net of a NURBS Surface or the polygon of a NURBS Curve. The lines along U and along V have a color each, named in the panel; at the corner U = 0, V = 0 there is a ring with an arrow in each direction. The whole net is drawn, also where a trimmed Face covers only a part of it. In a periodic direction the last point is joined to the first.
- **Mesh** (off by default): the triangles with their sides and points, or the samples of an Edge.

The point under the pointer lights up in the list and the row under the pointer in the view. A click on either picks the point: it stays marked, the list scrolls to it, and its row and column of the net stand out. The selection does not change by it. The Escape key or a click elsewhere lets go of it.

A net of many points is drawn with small marks and thin lines, so that the Surface stays visible between them.

## Costs

- The request takes O(lanes) of a Face, O(knots + control points) of a NURBS Surface, the length of an Edge, and counts the mesh the display holds. Only with the mesh switched on are its triangles sent.
- 24 bytes per control point, 8 more with weights: 1,000 points are 32 kB.
- The view draws the net on the overlay, one path per direction: a few thousand points per frame are no load. Finding the point under the pointer is O(points) per movement.
