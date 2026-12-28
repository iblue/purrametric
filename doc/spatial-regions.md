# The regions of a 3D sketch

This document specifies which areas the curves of a spatial sketch bound and what a feature does with them. The regions of a planar sketch are described in the module `regions` of `pm-sketch`; the curves of a spatial sketch in [space-curves.md](space-curves.md); the rule that decides whether curves lie in a plane in [surface-features.md](surface-features.md), "The plane rule".

**Goal:** a contour drawn in space that is flat is as good as one drawn in a plane: it is shown, picked, extruded and referred to in the same way.

## Principles

1. **Each flat closed contour counts for itself.** What else lies in the sketch, a path, a contour in another plane, one that is not flat, takes no region from it.
2. **One place.** A region carries its plane. A feature that takes regions asks for the sketch laid into that plane (`SketchEntry::in_plane_of`) and then works as on a planar sketch, with the same names. There is no branch for spatial sketches in a feature.
3. **The normal belongs to the contour, the direction to the moment a feature is made.** The names of regions say on which side of an entity the region lies, so they need a normal that comes from the contour alone and goes along with it. Where a new Extrude goes is a proposal to the user: the kernel says once whether it starts reversed, and the feature stores that in its `flip`.
4. **No silent gap.** Curves that close a contour but bound no region say why.

## Which curves bound regions

| Curves | Regions |
|---|---|
| a closed contour in one plane, within the linear resolution | those of a planar sketch of the same curves |
| several contours in one plane, touching or not | one planar sketch: a circle in a square is a hole of it, and a disc of its own |
| a curve that belongs to contours in two planes (an edge of a wireframe box) | it bounds in both; the box has six regions |
| a curve on no cycle (a path, a line that stands on a corner or pierces the area) | bounds nothing and changes nothing |
| a line across a contour in its plane | divides it |
| a contour slightly off its plane, beyond the linear resolution | none; `NotFlat` with the distance |
| contours of which each lies in one plane with the next, but not all together | none of them; `NotFlat` with the distance of all from the plane they come nearest to |
| two contours at the tolerance of one common plane (neither surely in it nor surely beside it) | none of the two; `NotFlat` |
| curves that close nothing | none; `NotClosed`, and no plane is looked for |
| the regions of one plane cannot be formed (e.g. curves that run along each other) | none in that plane; `Failed` with the reason; the other planes keep theirs |
| an entity without a valid curve | bounds nothing; `Failed` with it; the others count |

Whether contours lie in one plane is a relation that is not transitive at the tolerance. All contours that are related through others are therefore decided together, so that the result does not depend on the order of the curves: with three contours at heights 0, h and 2h, one in another, all are regions with holes for a small h, none has a region where 0 and 2h lie too far apart but h joins them, and each is a region of its own for a larger h. To choose the first two in the middle case would say of a contour that it is a hole of one and not of the other for no reason the user can see.

## The side of a region

Seen from its normal, a region lies **left of the entity with the smallest name on its outer contour**, in the direction of the entity. An entity with the region on both sides (it runs into the area) is passed over; if all are such, the first piece of the smallest one decides.

- The rule uses only the contour: another contour, a dimension, or a turn of the contour through the vertical changes nothing.
- A closed chain of a path runs along its smallest entity by the same rule.
- Two regions in one plane may have opposite normals. The side of a profile is that of the **first region chosen**; the others are seen from there. The UI keeps the direction of an extrusion when the first region changes to one with the opposite normal.

## The direction of a new Extrude

| Normal n of the first region | Starts |
|---|---|
| n · Z above the tolerance | along n |
| n · Z below it | reversed |
| upright (within the linear resolution over the size of the region) | to the side a sketch on the nearest base plane faces (Front −y, Right +x) |
| region of a sketch in a plane or on Faces | along the normal of the sketch, as before |

The kernel sends this with the region (`RegionView::starts_reversed`). The Extrude is the only feature whose Flip turns it over against the normal of a region: that of the Revolve is the sense about its axis, and Sweep, Loft and Planar Surface have none that starts from the region.

## Features

| Feature | Regions of a 3D sketch |
|---|---|
| Extrude (every operation, so also cuts; solid, wall, surface), Revolve, Sweep | the regions of one plane; `Sketch.NotInOnePlane` names those outside the plane of the first |
| Loft | the regions of each plane are a section of their own |
| Planar Surface | the regions of one plane, as every boundary of it |
| wall or surface of regions and curves | the curves must lie in the plane of the regions, otherwise `Sketch.NotInOnePlane` |
| Convert and the other derivations | as the regions of a planar sketch; an edge two planes share is taken once |
| Rib | takes curves only, no regions, and keeps `Parameter.ProfileInSpace` |
| wall of curves of a 3D sketch without a region | keeps `Parameter.ProfileInSpace` |

Closing a sketch selects its regions for the next feature; closing a 3D sketch selects nothing. Its curves may be a path as well as a profile, and a flat path that crosses itself encloses a region that nobody drew as one: preselected, that region would join the profile of a sweep along the path. The user picks the regions in the view, or the sketch in the tree, which stands for them.

A feature whose region is gone because its contour left the plane fails with `Reference.NotFlat` and the distance; if an entity of the contour is gone or the contour is open, the reference is lost as in a planar sketch.

## Costs

For n curves on cycles in p planes with s curves each: the arrangement of all curves in space, whose pairs come from a tree over their boxes; per plane the search for its curves, each against the plane in O(1) for a line or an arc, and a plane through all of them, O(s), per curve that is not in it at first; per pair of planes a test in O(1) that tells most apart; per plane the arrangement of its curves. Without a closed curve nothing is searched.

Measured in the release profile on lattices of lines along x, y and z, in which every line lies in two planes:

| Lines | Regions | Arrangement in space | In all |
|---|---|---|---|
| 54 | 36 | 0.4 ms | 1.3 ms |
| 540 | 450 | 3.2 ms | 15.7 ms |
| 1944 | 1728 | 12.2 ms | 86.7 ms |

The arrangement in space is made for every spatial sketch, also for one that turns out to be an open path, since only it tells whether curves that cross between their ends close a contour. For a path of a few curves with a spline that is on the order of a hundred Newton solves and a thousand evaluations of the curves.

## Open points

- **The two sides exchanged.** Two regions beside each other whose bounds are the same up to the sides keep apart by the sides alone. If an edit leaves the contour with another smallest entity that runs the other way round it (the smallest one is deleted), the normal turns over and with it every side in the name. The reference still finds the region by its entities where that is unambiguous; a second comparison with the sides exchanged is left out, since it would relate the two regions to each other.
- **A bent contour connected to a flat one** (one bent side of a wireframe whose other sides are flat) has no region and no gap: a gap is told only for connected curves of which none bounds a region.
- **Rib and walls** of curves of a 3D sketch that lie in one plane could take that plane as the surface Extrude does.
- **A sketch as a whole** whose regions lie in several planes is no profile of an Extrude: the user chooses the regions of one plane.
