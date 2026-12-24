# Which solution a sketch takes

This document says which of the many solutions of its constraints a sketch takes when something changes, what happens where the nearest one is useless or is not found, and when constraints count as contradicting each other. The rows of the constraints are in [space-curves.md](space-curves.md) (The rows of a constraint in d dimensions), what a sketch takes from the model in [sketch-outside.md](sketch-outside.md).

**Status:** built (2026-12-23), to be signed off.

## Goal

A dimension, a relation or a changed model moves a sketch as little as it has to, and keeps what the user has drawn: a line stays a line, an arc keeps its opening. Constraints that can hold are found to hold wherever the sketch starts from, what is reported as solved is solved, and only constraints that contradict each other are reported as such.

## Principle

**1. The closest solution is taken, unless an entity vanishes in it.** The solve moves the points as little as it can in sum (`GaussNewton::solve`). This is what the user sees in nearly every edit, and it is fast.

**2. A solution in which an entity vanishes is not taken if there is another.** The rows of the constraints hold as well for an entity of no size: an angle for a line of no length, a tangency for a circle of radius 0, equal distances for an arc whose points fall together. Where an entity has to turn, the closest solution leads there: a free line turned by w comes out with cos w of its length, and from a right angle on with none.

An entity of the user vanishes if both hold for one of its sizes:

- **As little is left of it as of a line turned nearly by a right angle:** less than a tenth of what it was, and less than a hundredth along what it was. A line the closest solution turns by w keeps cos w of its length and cos² w of it along its old direction, so for a turn alone both say the same: more than about 84°. An entity that collapses without turning falls below them as well.
- **It could be longer in the direction it has now.** This is asked of the constraints at the solution, with that direction held.

| Entity | Its sizes |
|---|---|
| line | its length |
| circle | its radius; it has no direction and vanishes where nothing is left of it, or less |
| arc of a circle | its radii to the start, the middle and the end, and the distances of the start from the middle and the end |
| ellipse and arc of one | both semi-axes, for the arc the distances of the start from the middle and the end as well |
| spline, text | none: its size lies in no fixed number of points |

**A radius has no sign.** For the solve it is an unknown that may pass 0: a line that touches a circle is dragged across its centre, and the circle shrinks to nothing and grows again on the other side. What is written is its size, and the side is the one the line lies on now.

**No curve runs through its own centre.** The relation of a centre with its own circle, arc or ellipse, and merging a point of the curve with it, are refused: only a curve of no size fulfils them.

**What gets short with what it hangs on is what the user asked for.** When the width of a rectangle goes from 100 to 5, everything between its sides gets shorter, whether the constraints determine its length or not. A line between the sides whose ends only lie on them could keep its length by standing at an angle; it does not turn, a twentieth is left of it along what it was, and it stays as the closest solution has it.

**3. Then the solution is followed.** What the constraints are off by at the start is taken back in parts, a sixteenth at a time, each solved from the solution of the part before (`GaussNewton::follow`); a part that is not found is halved, down to a sixty-fourth of that. So what holds at the start holds all the way. On that way every group of points that hang together by entities has a rigid motion as a whole, at a ten-thousandth of the cost of moving its points one by one: what is free moves and turns first, and is deformed only as far as the constraints ask for it.

**4. At a right angle nothing tells the side.** Where a line at a right angle to another has to become parallel to it, turning changes nothing at first order, and shrinking does. If following from the start leads nowhere or to an entity of no size, it is done once more from a place a little beside the start, which decides the side, and what would vanish keeps its size on the way.

**5. A contradiction is what cannot change.** A constraint that does not hold and cannot change without one that holds contradicts it; this is asked beside the start, where nothing is at a right angle by chance. It is reported at once, with the constraints in conflict.

**6. What is measured across a direction is measured across it wherever it turns.** A point on a line, parallel lines, a point on a fixed curve and the continuity of curves have in space two rows across a direction. The two directions these are measured along turn with it. With directions fixed at the start, a turn by a right angle hid a whole component: a point drawn onto a circle ended 20 mm below it and was reported as solved.

**7. A cut corner stays cut on its inside.** A fillet and a chamfer leave the sharp corner as a point on the curves of both segments, beyond the ends they were cut back to. The rows (the point on the curves, the distances of the chamfer, the tangencies of the fillet) hold as well with a segment on the other side of that point, and where the corner goes past the far end of a segment, or the far end past the corner, the closest solution has it there: the vertex of the model a corner hangs on moves far, or either is dragged. A solution in which a segment left its side of the corner, or the cut came to nothing, is not taken if there is another. It is sought from a start in which the corner is cut anew where the solution has it, by as much as the solution cuts off, towards the far ends as the change found them, and if that does not help, as the solution has them. Everything else starts where it was, so it stays as near as by 1. This holds for a drag as well, as the next step of the pointer goes on from this one and would never get the corner back.

What is asked is the side a segment lies on in the sketch before the change. A corner is known by what it consists of: a point on the curves of two segments, one end of each of which a line or an arc joins. Another point on the curve of a line, e.g. one the user put on its extension, has no such side: a line may be drawn out over it.

## Cases

| The direct solve | Little is left of | What is taken |
|---|---|---|
| finds a solution | nothing | the direct solution |
| finds a solution | only sizes the constraints determine in the direction they have now | the direct solution |
| finds a solution | a size that could be longer | the solution that is followed, if fewer entities vanish in it; else the direct one |
| finds none | – | `Overconstrained` with the constraints in conflict, if some contradict each other (5) |
| finds none | – | else the solution that is followed; if there is none either, the error of the direct solve |
| of a drag | – | what the direct solve gives: a step of the pointer is short, and the next one goes on from it |
| finds a solution, of a drag as well | a circle, whose radius is below 0 | the circle of that size, touched from the other side, if it fulfils the constraints so; else the circle would degenerate |
| finds a solution, of a drag as well | a segment of a cut corner is not on its side, or the cut is gone | the solution from the corner cut anew, if fewer corners are so in it; else the one found |

## At the bound

The bound is a choice, and the result jumps there. A free line of length 10 beside a held one, with the angle between them set:

| Angle | Length after it |
|---|---|
| 30° | 8.66 (the closest) |
| 60° | 5.00 |
| 80° | 1.74 |
| 84° | 1.05 |
| 85° | 10.00 (followed) |
| 90° | 10.00 |
| 120° | 10.00 |

A bound nearer to the right angle would let more lines come out as stubs, one farther from it would follow more solutions that are fine and would move points further than they have to. A line drawn by hand as good as horizontal and then made vertical turns by 85° to 90° and keeps its length. Keeping the length at every angle would be another principle than the closest solution, and would change the result of most edits of free geometry.

The width of a rectangle of 100 × 40 dimensioned to a smaller value, with a line across it whose ends lie on its sides, drawn horizontal or 8 mm off:

| Width | Horizontal line | Line 8 mm off |
|---|---|---|
| 50 | 50.00 | 50.64 |
| 9 | 9.00 | 12.04 |
| 5 | 5.00 | 9.43 |
| 1 | 1.00 | 8.06 |
| 0.1 | 0.10 | 8.00 |

All of these are the closest solution. The bound as a share of the length alone, without the direction, was built first and rejected: at a width of 9 it let the line stand up to 92 mm.

## What it costs

- **Where enough is left of every size:** the sizes of the entities are compared before and after, O(entities). The result is that of the direct solve to the bit.
- **Where little is left of one, or the direct solve fails:** one decomposition of the rows to tell what could be longer or is in conflict. The common failure, a second dimension on what has one, ends there.
- **Where the solution is followed:** up to twice the steps of a followed solution, with four further unknowns per group of points (seven in space). The motion of a group enters every row of its points, so the system is dense.
- **Where a corner was cut:** which corners were is told from the constraints and the entities, O(constraints + entities · log entities), at every solve. Where one is not on its side, up to two solves more.

## Not included

- A contradiction only among constraints that do not hold at the start is not told by 5. It is followed first and fails after that.
- A spline or a text that is drawn together is not seen as vanishing.
- A drag that takes an entity to nothing does so, as before.
