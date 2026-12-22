# Construction plane

This document specifies how a construction plane (`PlaneFeature`) is made of picked objects, how its page takes them, and where the plane is drawn. The ways to make a plane themselves are described in the code (`PlaneDefinition` in `pm-features`); the construction point and the construction axis have documents of their own ([construction-point.md](construction-point.md), [construction-axis.md](construction-axis.md)).

## Goal

The user picks the objects the plane is to be made of, in any order and also before starting the command, and sees the plane. What each object is for follows from its geometry, not from a list to choose from first or a box to click first. The most frequent plane stays the fastest: with a face selected it is the command, the distance, OK. Of the 800 parts of the library with a construction plane, 655 have one at a distance ([analysis](../kernel/library/analysis-2026-11-03.md)).

## Principle

- **The kernel decides.** It classes the picked objects by their geometry and answers with complete definitions (`PlaneDefinition::of_picks`, request `PlaneWays`), the one meant first in front. The UI holds the list of picks and shows the answer; it knows no rule of the table.
- **The table decides, not an order of trying.** Which way comes first is written down for every combination of objects, and where it depends on where the objects lie, the condition is named (a point on a circle).
- **What is offered works.** Every way of the answer is regenerated in the input before it is offered. A way of the table that makes no plane of these very objects is left out.
- **The user has the last word.** Every way can be chosen from the list of the page, also one that does not fit the picks; the objects that still fit stay. A plane that exists keeps the way it was made until the user changes it.

## Which plane the picked objects make

A pair is read in the order plane, line, curve, point, whichever was picked first. Of two objects of the same kind the first picked comes first, which gives the normal its side. A plane is a base plane, a planar Face or a construction plane. A circle, an arc and a Face of revolution stand for their axis wherever the table says line.

| Picked | Ways, the first in front |
|---|---|
| plane | parallel at a distance |
| straight line | at an angle about it; perpendicular through its middle |
| circle, arc, Face of revolution | at an angle about its axis |
| two planes | in the middle: halfway between parallel ones, bisecting crossing ones (the page offers the other bisector) |
| plane, line | through the line at an angle from the plane |
| plane, point | parallel through the point |
| two lines | through the first and parallel to the second, which is through both where they lie in one plane |
| line, point | perpendicular to the line through the point; through both, if the point lies off the line |
| circle or arc, point on it | perpendicular to the curve at the point; perpendicular to the axis; through the axis and the point |
| circle or arc, point off it and off its axis | perpendicular to the axis; perpendicular to the curve at the place nearest to the point; through the axis and the point |
| circle or arc, point on its axis (its centre) | perpendicular to the axis; every place of the circle is equally near, so none is meant |
| another curve, point | perpendicular to the curve at the place nearest to the point |
| two points | halfway between them |
| three points | through them |
| anything else | none |

Left out because they make no plane: two lines on each other, three points on one line, a line along the normal of the plane its angle is measured from, two points at the same place.

**Line and point.** The plane perpendicular to the line comes first, and through both second. A point on the line, the usual end Vertex of an Edge, leaves only the first; a point off the line allows both, and one rule for both cases is easier to foresee than a change of the way with the position of the point.

**Angles.** The angle 0 is the plane through the line and the point or the second line, so these ways start at 0. From a plane, or from nothing, the angle is free and starts at a right angle.

## The page

| Situation | What the page shows |
|---|---|
| New plane from the toolbar | the list "Picked objects" with the selected objects, the way "Automatic", and below it the way the kernel chose with its distance or angle |
| Nothing picked | a plane parallel to Top at the default distance, which can be confirmed |
| The picks make no plane (yet) | the picks and a message; no distance, no preview, OK is disabled |
| New plane from the context menu of a face or a plane | the way "Parallel at a distance" from that object |
| Existing plane | the way it is made, with a field for each object |

- A pick adds an object to the list; picking it again takes it out. What the user typed stays while the way stays the same: the distance and its direction, a free angle and its direction, the other bisector, the side of the normal.
- The list of ways has "Automatic", then those that fit the picks, then the others. Choosing a way replaces the list by a field for each of its objects. A way that fits is taken as the kernel made it; for another one each pick goes into the first field that takes it. "Automatic" puts the objects of the fields back into the list.
- A field that holds nothing the user picked shows what stands there until then (the origin, a base plane) as a proposal. After a pick the next such field takes the next pick (`fieldAfterPick`), so that picking an Edge and then its Vertex fills both fields.
- While the kernel has not answered for the picks, the draft is neither previewed anew nor applied (`isDecided`). An answer for picks the user has changed since is dropped. The picks survive a restart of the kernel by their names; the new session is asked again.

## Where the plane is drawn

The frame of a plane, on which sketches lie, has its origin at the foot of the origin of the world, so that a sketch stays where it is when a face changes its size. That place can lie far off the part. The plane therefore carries a second place for display alone (`PlanePlace`): the middle of the objects it is made of, as they lie on it, and how far they reach from there.

| Way | Objects that give the place |
|---|---|
| at a distance | the Face, or the place of the construction plane |
| parallel through a point | the Face or the plane, and the point |
| through three points, halfway between two | the points |
| perpendicular to a line | the foot of the line, and the point |
| perpendicular to a curve | the place on the curve, and the point |
| between two planes | both |
| perpendicular through the middle of a line | the middle |
| about a line | the line, and the point or the second line; not a plane the angle is only measured from |
| fixed, taken in context | its point |

A plane made of base planes or base axes alone has no place and is drawn about the origin of its frame, as the base planes are. The copies of a plane by a pattern or a mirror carry the image of its place.

The view draws a square about the place: as large as the share of the model that the base planes take, measured from the middle of the model instead of the origin of the world, at least large enough to hold the objects (`placedPlaneHalfSize`). The mark of the distance stands at the middle of the source for the same reason (`Feature::parameter_marks`); it runs parallel to the line on which the number is defined, so a drag changes the number as before.

Neither the frame nor the file format changes: the place is computed at every regeneration.

## Open points

- A plane tangent to a Face, with several solutions on a cylinder, and the plane of a circle or a flat curve. Both would join the table: a Face of revolution with a plane or a point, and a circle alone.
- A plane perpendicular to a curve at a share of its length instead of a point. Today it takes a construction point.
- A plane perpendicular to a plane through two points.
- A plane perpendicular to a curve through a point that is equally near to several places of it (the centre of a circle or an ellipse) stands at one of them, which the point does not say; the page can still make it when the user chooses the way by hand.
- The construction axis takes the same list once it is built ([construction-axis.md](construction-axis.md)).
