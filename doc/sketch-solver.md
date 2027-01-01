# Which solution a sketch takes

This document says which of the many solutions of its constraints a sketch takes when something changes, what happens where the nearest one is useless or is not found, and when constraints count as contradicting each other. The rows of the constraints are in [space-curves.md](space-curves.md) (The rows of a constraint in d dimensions), what a sketch takes from the model in [sketch-outside.md](sketch-outside.md).

**Status:** built (2026-12-23), to be signed off.

## Goal

A dimension, a relation or a changed model moves a sketch as little as it has to, and keeps what the user has drawn: a line stays a line, an arc keeps its opening. Constraints that can hold are found to hold wherever the sketch starts from, what is reported as solved is solved, and only constraints that contradict each other are reported as such.

## Principle

**1. The closest solution is taken, unless an entity vanishes in it.** The solve moves the points as little as it can in sum (`GaussNewton::solve`). This is what the user sees in nearly every edit, and it is fast. Where the constraints hold already as well as the solve aims for (`CONSTRAINT_TARGET`), nothing moves, to the bit: an edit that only adds what holds where it is put, e.g. a chamfer, an image or a pattern, leaves every point where it is. Where they hold within the resolution at which a sketch counts as solved (`CONSTRAINT_RESOLUTION`), e.g. in a file with rounded numbers, the solve takes them to its target. Where it does not get there, or only at a place farther away than the linear resolution, the sketch stays as it stands, so that a sketch that is solved again and again does not creep. A more exact solution far away is no better one: with conditions that say little about where a point lies, e.g. a G3 of curves that lie on one line, it was found 400 mm along that line, in an edit that changed nothing. That matters where a condition is met only at its extreme, e.g. a distance as long as the lines between its ends: a residual within the resolution leaves the place open by its square root there, up to a tenth of a millimetre. Where the solutions bend so sharply that a move towards the closest one could only creep (`GN_CREEP_SHARE`, `GN_CREEP_REACH`), e.g. a point at the end of a long arm that turns about a sharp bend of a spline, the solve ends there: all the moves it has left would take a point less than a tenth of a millimetre on, and a drag would wait for them.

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
| conic | the three sides of its triangle; it vanishes as well where its apex reaches its chord or passes to the other side of it, and where its shoulder leaves the way from the middle of the chord to the apex |
| spline, text | none: its size lies in no fixed number of points |

**A radius has no sign.** For the solve it is an unknown that may pass 0: a line that touches a circle is dragged across its centre, and the circle shrinks to nothing and grows again on the other side. What is written is its size, and the side is the one the line lies on now.

**No curve runs through its own centre.** The relation of a centre with its own circle, arc or ellipse, and merging a point of the curve with it, are refused: only a curve of no size fulfils them.

**What gets short with what it hangs on is what the user asked for.** When the width of a rectangle goes from 100 to 5, everything between its sides gets shorter, whether the constraints determine its length or not. A line between the sides whose ends only lie on them could keep its length by standing at an angle; it does not turn, a twentieth is left of it along what it was, and it stays as the closest solution has it.

**3. Then the solution is followed.** What the constraints are off by at the start is taken back in parts, a sixteenth at a time, each solved from the solution of the part before (`GaussNewton::follow`); a part that is not found is halved, down to a sixty-fourth of that. So what holds at the start holds all the way. On that way every group of points that hang together by entities of the user has a rigid motion as a whole, at a ten-thousandth of the cost of moving its points one by one: what is free moves and turns first, and is deformed only as far as the constraints ask for it.

A group ends at a point that cannot move: the origin, a point of the model, a point that a constraint fixes, as what is turned along ends there (7). What is connected only through such a point does not go along: two lines from the origin are two groups, and where one has to turn, the other stays where it is. A group is held at the points where it ends, each at the cost of moving a point: it turns about one of them for as little as a free group turns, and hanging on two it has to be deformed. Where the start is taken back because a point of a conic was merged into another one (below), only the conic comes from where it had the point; everything else that hangs on that point sees it where it is.

It starts where the solve does, where the points the model moved lie at their new places already and what hangs on them does not. A conic can be torn there before anything is solved: a chord moved past its apex has the apex on its other side, or the shoulder outside, and so has a conic one of whose points was merged into another one far away. Only then what the change moved is taken back to where the conic had it (`System::start_as_it_lay`), and its way is followed like every other. Doing so always would lead an edge that turned far along straight ways, on which it shrinks, and what hangs on it with it.

Nothing else is torn there, but the way from there may lead nowhere: an arc whose centre the model took out of its circle has radii that differ by up to the whole way, and taking these differences back evenly brings the centre from far away or not at all. In space the arc then closed to a point pair, which no equation refuses. So where something still vanishes or nothing is found, and the model moved, the same is tried once more with what the model holds where it was. The same holds for an arc or an ellipse one of whose points was merged into another one far away, as its centre is put onto the origin: the second try starts with the entity where it had its own point, and takes it along to the other one. Such an entity has two sizes to be measured by, the one it had with its own point and the one the merge itself gives it, and vanishes only where little is left of both: an arc whose end is put close to its start is short because the user asked for it. On that way the model takes the points along straight, an edge on an arc too, which is no arc in between; so an edge that is held point by point has no equations of its own.

**4. At a right angle nothing tells the side.** Where a line at a right angle to another has to become parallel to it, turning changes nothing at first order, and shrinking does. If following from the start leads nowhere or to an entity of no size, it is done once more from a place a little beside the start, which decides the side, and what would vanish keeps its size on the way: a distance by a condition of its own, a size that is an unknown itself (the radius of a circle, the place of a shoulder in the triangle of its conic) by its weight. Such a size that is an unknown is held from the first try on. Where the rest cannot give way in its place, as all corners of a conic are fixed and its fullness alone can change, neither try finds a way, and the start is tried once more with nothing held.

**5. A contradiction is what cannot change.** A constraint that does not hold and cannot change without one that holds contradicts it; this is asked beside the start, where nothing is at a right angle by chance. It is asked where the solve starts, with what the model holds where it is now, and is reported at once, with the constraints in conflict. Where a solve fails and the state with the smallest residuals shows no conflict, the start is asked as well: rows may depend on each other only where what held before still holds, as those of two fullnesses on two instances of one conic.

**6. What is measured across a direction is measured across it wherever it turns.** A point on a line, parallel lines, a point on a fixed curve or a spline and the continuity of curves have in space two rows across a direction. The two directions these are measured along turn with it. With directions fixed at the start, a turn by a right angle hid a whole component: a point drawn onto a circle ended 20 mm below it and was reported as solved.

**7. A curve leaves another one to the side it did.** A tangency, a continuity and parallel or collinear lines ask for one direction, not for its sense, and perpendicular lines for a right angle, not for which. So their rows hold as well where one of the curves is turned half around at the point they share. That point is the one the relation is formulated at, also one that only the model puts on both (principle 12 of [curves in space](space-curves.md)). Where one of them turns by more than a right angle, e.g. with the edge of the model it is, the closest solution turns the other one against it, by what is left to half a turn: a spline that continued the edge comes out as a cusp, a line lies back over the edge at half its length, a line that stood on the edge stands on its other side, in the body. A curve that the edit cuts back from the point, as a chamfer does, or trims to it still leaves it as before: its direction is taken in the same sense on both sides of the edit, whether it ends there or runs through.

So where a curve leaves another one, at an end on it, to another side than before the change, held there by the same relation, or where no solution is found or it had to be followed (3), the solve starts again with what hangs there turned along: at the shared point what hangs together with one of the two curves is moved with the point and turned about it as the other curve turned. The starts are tried in this order; which solution is taken is said under **Starting again**.

1. **What hangs on what moved before the solve:** at every shared point where one curve moved and the other hangs on it, the other one, also where it did not change its side. What moved is a curve of the model, or an instance of a pattern whose step has a new number, or that goes along a curve that was cut or has other instances.
2. **Along with the model, without a turn:** what hangs together with a curve that changed its side, and stands on a point of the model that moved, goes with that point and keeps its direction. This is for what stands on the model without a relation on its direction there.
3. **From the solution, turned back there** (`Sketch::turned_back`): everything lies as the best solution so far has it, and at the points where a curve changed its side one of the two is turned back (see below).
4. **What gave way:** at the points where a curve changed its side the one that turned less, or the other one if nothing of it can move.
5. **The other one:** as 4, with the curve that turned more.
6. **With the conics bent that are to run on in a curvature** (`Sketch::conics_run_on`), where nothing is found, a conic is turned over or something vanishes (see below).
7. **From the solution, with the conics it turned over put back** (`Sketch::conics_put_back`), in four ways (see below).

**A joint that runs past a short leg.** Where a dimension makes two curves larger that run on in one another, their joint moves, and the closest solution leaves the points next to it about where they were. If the joint moves farther than the first leg of a spline, its handle or a short line is long, it runs past the other end of that, and the curve comes back on itself in a cusp. This is no rare case: a sketch drawn roughly and then dimensioned twice as large had one at every tangency of a spline that was tried. The starts that carry something along from the stored state (1, 2, 4, 5) do not help, as from there the joint has to go the same way again. In the solution the lengths hold already, so there only what flipped is turned back:

| At the joint ends | What is turned back |
|---|---|
| a spline by control points | as many points after its end as the relation has orders, bent onto the other curve as when the relation is added ([space-curves.md](space-curves.md), principle 10) |
| a spline through points, by its leg | its handle |
| any other curve | what goes along with it, in the shape it had, by the table below |

The legs of a spline are as long against the chord between its ends as they were: with a leg of its old length a spline that became a hundred times as large would turn at the joint as in a needle. Where both curves can be turned, the one is whose turn moves the points less, as the closest solution would; so a short line is turned and not the long one with all that hangs on it.

**A conic that turns over.** What holds a conic holds as well with its apex on the other side of its chord. Where a change takes a corner of its triangle past the line through the other two, e.g. an end merged into a point behind the apex, the closest solution leaves these about where they were and the conic is turned over, without a curve that leaves another one. Followed from the start (2) it often comes back on its side, but not where something else would vanish on the way. The starts from the stored state do not help here either, so in the solution one corner is put back over the side the other two make. What holds the other corners decides which way leads to a solution, so four are tried, all conics that turned over in the same way, as they may be images of each other:

| What is moved | Where it goes | What stays |
|---|---|---|
| the apex | to where it lay over the chord | the ends |
| the end | to where it lay over the leg of the start | the start and the apex |
| the start | to where it lay over the leg of the end | the end and the apex |
| the apex | to its mirror image at the chord | the ends, and the lengths the legs have in the solution |

"Where it lay" is its place in the triangle before the change, turned and scaled onto the side that stays. The shoulders go into their triangles (9), also those of the conics that share the corner. A corner that is held stays, and its conic with it.

**A conic that is to run on in a curvature.** The curvature at the end of a conic, and its change even more, are far from linear in the length of the leg there and in the fullness: a solve that starts with another curvature may run past the conic it looks for, or straighten two conics onto their legs until there is no curvature left that differs. But the conic is known in closed form: where the tangent, the curvature and, for a G3, its change are given, the end keeps its distance from the tangent, and one number is open ([sketch-chamfer-conic.md](sketch-chamfer-conic.md), principle 6). So at every G2 and G3 of the sketch at which a conic ends, the solve starts with it bent so. Of the ways that move no point that is held the one is taken in which the corners move least:

| The joint | What gives way | What stays |
|---|---|---|
| G3 of two conics, nothing holds the fullness of either | both fullnesses, at the curvature at which the changes agree | every corner, but for the turn of the legs onto one tangent halfway between them |
| a conic whose fullness is held | the length of its leg; for a G3 its other end as well, along the tangent | the fullness |
| any other conic | the fullness, for a G3 with its other end, with the length of its leg, or with both by as much | the leg, or the end |

Where the end of the conic lies on the other side of the tangent than the one to which the other curve bends, there is no such conic, and this start gives none. The solve still finds a solution where the tangent can turn so far that both bend to one side, as with flat curves; otherwise the change is refused.

**A new continuity that holds in a cusp alone is refused** (`Sketch::new_cusp`): the curvatures agree as well where one curve turns back over the other.

**From what is turned along (1, 2, 4 and 5) it goes on** until nothing is left that hangs on it. Every point is moved once:

| What | Goes along |
|---|---|
| what hangs together with it by its entities | as one, up to a point that is held or was moved already; the step of a pattern joins nothing, and neither does what a derivation yields: the model puts each of its points in its place, whatever the others do. The sharp corner of a fillet or a chamfer is a point of both segments still and goes with them |
| a spline whose other end stays (it is held, was moved already, or ends the step of a pattern) | the half of its points next to the end that moves, with its handle. The other half goes the way of the other end. A spline bends; a line, an arc, a conic and a spline that is free at the other end move as one, a conic whose other end is held with its apex and its shoulder |
| a curve held to it in one direction or at a right angle, at an end or at a point inside | with the point, turned as the curve turned |
| an instance of a pattern, a copy on another turn of a Surface Sketch | never by itself: it lies where its original and the step put it. If it hangs on a curve, its original is moved so that the image comes to lie right |
| a point held mirrored to a moved one | to its mirror image; what hangs together does not reach from a point to its mirror image |

| The relation | The sides |
|---|---|
| one direction, both curves end at the point | on from the other, or folded back over it; one that is folded back is on no side |
| one direction, one ends on the other (at a fraction of it, on it) | to its start, or to its end |
| a right angle, in a plane | to the left of it, or to the right |
| a right angle, in space | none: the line may turn all around |

What this does not touch: a fold the user drew stays one, a change of the side that the dimensions ask for is taken (no solution has fewer), and a drag has no other starts for it, except for the arc of a table row in 10.

**8. A cut corner stays cut on its inside.** A fillet and a chamfer leave the sharp corner as a point on the curves of both segments, beyond the ends they were cut back to. The rows (the point on the curves, the distances of the chamfer, the tangencies of the fillet) hold as well with a segment on the other side of that point, and where the corner goes past the far end of a segment, or the far end past the corner, the closest solution has it there: the vertex of the model a corner hangs on moves far, or either is dragged. What is asked is the side a segment lies on in the sketch before the change, and whether the cut came to nothing. A corner is known by what it consists of: a point on the curves of two segments, one end of each of which a line or an arc joins. Another point on the curve of a line, e.g. one the user put on its extension, has no such side: a line may be drawn out over it.

Where a corner is turned over, it is cut anew where the solution has it, by as much as the solution cuts off, and the solve starts from there: first towards the far ends of the segments as the change found them, then as the solution has them. Everything else starts where it was, so it stays as near as by 1. This holds for a drag as well, as the next step of the pointer goes on from this one and would never get the corner back.

**9. The shoulder of a conic is kept in its triangle.** The points move as little as they can, with this one exception: what is kept small for the shoulder is its way from its place in the triangle of the ends and the apex, not from its place in the sketch. So a conic keeps its fullness when its triangle moves, and where something asks for another fullness, the shoulder gives way and not the triangle ([sketch-chamfer-conic.md](sketch-chamfer-conic.md), principle 8). An equation that is off by no more than the linear resolution asks for nothing: there the shoulder weighs as much as a corner. What little the triangle gives way by it gets back: the solve goes on from the solution with the shoulders wanted where they came to lie. Where two equations ask nearly the same of a light shoulder, the steps stop short of the target; the last ones are then taken from the solution with the shoulders as heavy as the corners. It is a change of variables: the solutions are the same, and only which of them is the closest changes. The place in the triangle is that before the change. A start of 7 turns some of the corners along and not always all, so it puts the shoulder into the triangle it makes, as full as the conic was, and the place there counts. The shoulder of an image goes with the triangle of the image in the same way; held at its old place it would hold back the one of the original.

**10. A drag comes out as if the pointer had gone slowly.** A step of the pointer is short, and the closest solution is what the user sees move. A long one, e.g. of a fast pointer, may lose something in it: the middle of an arc pulled half around its centre draws the ends together, a rounded corner pulled past a far end is turned over. In short steps nothing of this happens. So where the solution of a drag loses something, i.e. an entity vanishes (2), a curve leaves another one to another side (7) or a cut corner is turned over (8), or where there is none, the drag is taken as the straight way of the pointer: in sixteenths, each solved from the solution of the part before, and a part in which something is lost halved down to a 64th. The result is taken if it loses less, and where the target has no solution, it goes as far along the way as there is one. What the pointer itself takes to nothing, e.g. an end of a line pulled onto the other one, goes there, and through it to its other side:

| What the pointer does | In short steps | What comes out |
|---|---|---|
| pulls the middle of an arc half around its centre, a tangent point of a rounded corner past a far end, all in one step | nothing is lost, or less | the end of the way in short steps |
| pulls an end of a line onto the other one | nothing is left of the line | a line of no length, as the pointer asks for it |
| pulls it past the other one | the line gets short, has no length and gets longer on the other side | the line turned around |
| pulls a sharp corner so near to a held far end that there is no room for the segment beside the cut, or a far end past the cut | the segment gets short, has no length and gets longer on the other side of the end it was cut back to, everything else goes on without a jump | the corner turned over |
| opens the lines at a rounded corner until they go straight on, and farther | the arc gets short, has no length, and its ends come apart on the other side | the corner turned over |
| pulls the free end of an arc over the line along which its other end runs on from another curve | the ends come together, and nothing leads out of there | the arc drawn anew on the other side of the line |
| pulls the free end of such an arc whose other end is held, beside that line | the arc is nearly straight and stays behind, as its centre is far away and would have to go a long way | the arc drawn anew to the pointer |

Where a corner is turned over, the constraints hold on both sides of nothing, and the closest solution goes through. With the far ends held there is no other one with the pointer where it is, almost always. Where everything is free there is: the whole corner pushed along, with a segment of any length, but none of these is the closest one, and nothing says which length it would be. So the corner is turned over by right there. When the pointer comes back the same way, the corner comes back on its side, unless it went on until the lines were nearly parallel, where the sharp corner or the centre of the arc is very far away, or went straight on.

**An arc drawn anew.** An arc that runs on smoothly from another curve at one end is told by that end, the direction there and its free end. In the last two rows it is drawn from these three, and the solve starts from there. The start is taken if everything pulled reaches its target and nothing is lost by it. Many arcs do so on the other side of the line where the first end can slide along it, and of these the choice is, in this order:

| What the arc keeps | When | Why |
|---|---|---|
| its radius, the first end slides | the pointer crossed the line, and an arc of this radius reaches it | near the line the closest solution keeps the radius and slides the end too, so nothing jumps: a small arc becomes its mirror image |
| its first end | otherwise | it is the only one where the end is held |

With the pointer beside the line but behind the first end, the arc that keeps this end is nearly a whole circle, as large as one likes. None with a radius of more than three times the distance of its ends is drawn: the arc waits on its side until the pointer is about 10° off the line. An arc that runs on at both ends is a rounded corner and goes the way of the row above. What no solve moves, e.g. a point of the model, stays where it is; an arc with such a centre is not drawn anew.

**What a drag does not go through.** Three states of no size are a trap: the constraints hold in them by themselves, and the next step of the pointer finds nothing that leads out. A drag ends before them, so that the pointer can go back:

| What would come to nothing | Why nothing leads out of it |
|---|---|
| a line that a constraint relates to another curve (a tangency, parallel, perpendicular) | without a length it has no direction, and the condition holds for every one |
| in space an arc whose start, middle and end come to lie on one straight line, also as its ends meet | they tell no plane, and its centre is in every one; in the plane its ends pass each other |
| an arc that runs on from another curve at one end, as with the pointer exactly on the line along which it leaves | its ends come together, and the conditions hold wherever its centre lies |

A solution that takes what is pulled farther from its target than it was is not the closest one, as the sketch before the step is a solution as well: it was found beyond a place the constraints pass once in a while, e.g. two lines at a rounded corner that come to lie parallel, with the sharp corner at infinity. It counts as none.

**How far the rest goes.** What follows the pointer goes as far as the constraints make it, by the closest solution, and no farther. How many times as far as the pointer that is has no bound: the factor follows from the constraints alone, and it changes without a step from one that nobody notices to one that looks like a throw. What a bound would refuse is a drag that has a solution, and exactly one, and the usual ones among them:

| What is pulled | What follows | How many times as far |
|---|---|---|
| a point of an arm near its fixed end | the far end of the arm | the length of the arm over the distance of the point from its fixed end |
| the middle of the arc at a rounded corner between two lines that are held | the centre of the arc | 3.4 at 90° between the lines, 7.5 at 120°, 29 at 150° |
| the shoulder of a conic whose apex and ρ are held | both ends, by the same way: the chord keeps its direction and its length | 1 / (1 − ρ): 2 at ρ = 0.5, 3.3 at 0.7, 10 at 0.9 |

Nothing is thrown by it: a small step of the pointer moves everything by a small step, and the way back leads back to where it was. In space it is the depth alone that is told by how far the rest goes (below), since the pointer does not say it.

**In space the pointer is a line of sight.** The user sees where the pointer is, not how far away. The application chooses a place on the line of sight (on the work plane, on an axis), and what is pulled goes there if everything else goes along with it. Everywhere else the line of sight comes first, and the depth of the place second:

| Solution closest to the sketch with what is pulled at the place chosen | What is taken |
|---|---|
| there is one, nothing goes more than three times as far in it as what is pulled, and nothing is lost | that one: what is held together in a plane stays in it as it is dragged along it |
| there is one, but something goes farther, or something is lost | the pull to the line of sight: the depth is a guess, and nobody sees why the sketch would have to come to lie so differently for it |
| there is none, as the constraints keep it off the place | the pull to the line of sight |

The pull to the line of sight weighs a point across the line as any drag does (10⁴), along it with 10, and what is not pulled with 1. So the point comes to lie under the pointer to about a thousandth of how far it is off in depth, and what follows holds it back in depth alone, for a few steps of the pointer. This is one goal, whether the constraints let the point get to the place or not. Two goals after each other, the place and then the line alone, jump: where a point is seen as near to the pointer by both, rounding decides between them, and the depth that one of them gives up comes back with the other.

What is pulled depends on what the user grabbed:

| What is grabbed | What is pulled |
|---|---|
| a point | the point to the pointer |
| a line, a spline, an arc whose radius the constraints hold (a rounded corner) | every point of it by the way of the pointer from where it was grabbed, each to its own line of sight |
| an arc whose radius can change | its centre stays, and the radius goes out to where the line of sight meets the plane of the arc; not to the place itself, whose distance from the centre says nothing where it lies off that plane |

The place itself is chosen by the application, as the work plane, the axis across it and an edge of the model may lie under one pixel, far from each other in depth, and nobody sees that before the view turns. So a dragged object lies on the work plane through where it was grabbed or on the axis across that plane through the same place, and nothing the pointer only passes over takes it off them. The pointer tells which of the two as it sets out, 14 pixels from where it began:

| The way so far | The pointer | The way from there |
|---|---|---|
| not told yet | within 3.5 pixels of the axis across the plane, and no axis of the plane as near | along the axis |
| not told yet | anywhere else | on the plane, along an axis of it where the pointer is near one |
| along the axis | within 14 pixels of it, or half as far off it as it has gone along it | along the axis |
| along the axis | farther off | on the plane, at the height where the drag began |
| on the plane | anywhere, also over the axis | on the plane |

A drag straight on never changes its way, as the angle that leaves the axis (27°) is wider than the one that takes it (14°). A height is thus something the user lets go at: the next drag begins there. Leaving the axis goes back to the height of the beginning, and not on at the height it has come to, since a hand that sets out along the axis by chance would otherwise take the object to a height nobody asked for. Tab takes another plane, through where the object is then, and the way is told anew. With Ctrl held the pointer follows no axis, and the drag goes on the plane.

A dragged point that comes over an object (a point, a curve, an edge of the model) shows it and stays on its way. It goes to the object when it is let go there, and gets its relation. In a planar sketch, where everything lies in one plane, it goes there at once.

A drag has no memory: every step seeks the solution closest to the one before it, not to the sketch as it was when the drag began. Closest to the beginning, an arc whose middle is pulled around its centre would hold on to where its ends were until they collapse, instead of turning along. The price is that a sketch may go on moving, by less and less, while the pointer moves out of its reach, where that takes the point a little nearer.

**11. An edit that can only take an entity to nothing is refused.** The rows hold for an entity of no size as well (2), so constraints that contradict each other for every line there is are fulfilled by a line of no length: horizontal and vertical at once, or a chamfer as long as its line. After such an edit the sketch is solved, but its regions and the features on it fail, at a place that says nothing about the cause. So where an entity of the user has a size in the sketch before the edit, or a new one as the edit makes it, and none in the solution that is taken, the edit is refused. A line whose end is merged into a point that lies on its other end had one, with its own end. The refusal names the constraints that hold the size at nothing: those the size depends on beside the start (5), where the constraints before the edit come first. It names the entity instead where one constraint does so alone, e.g. a length of 0, which contradicts no other; where a tool made one of them in this edit, e.g. the distance of a chamfer, as the user cannot see what a refused edit made; and where none are found.

A line may also be drawn without a length: between two points of their own that lie at one place, e.g. from the origin to a vertex of the model that lies there. It had no size before, so nothing takes it from it, and with the model it may get one, so it stays. But it has no direction, and a constraint that takes one from it (a distance from it, an angle to it, a relation along it, a point on it: `Constraint::directions`) would be solved with whatever the last digits leave, and contradict itself after the next change of the model. Such a constraint is refused with `NoDirection` and the line.

A line can come to have no length with a change of the model as well, and a constraint that takes its direction is not fulfilled by it either, although the solve ends there. It divides by the length plus a guard of 1e-12 mm, so a distance d from a line of the length L is read as d · L / (L + 1e-12): a dimension of 20 mm where only 21.15 mm are possible holds for a line of 1.7e-11 mm. So the sketch fails there as one whose constraints contradict each other, and is found again when the model is changed back.

Nothing is left of a size as well where the solve ends a little before that. Some rows hold for a size of nothing alone and change by its square, e.g. the middle of an arc on the middle of a side that ends where the arc does: a solve stops as soon as the square is within its target, at about a micrometre. A length of a micrometre that is asked for looks the same. So the constraints are asked twice more, with the two points at one place and with them ten times farther apart than such a square can leave them: where they hold with the first and not with the second, the size is nothing. A length that is asked for does not hold with the first, and one that is free holds with both. The same is asked of the way from the shoulder of a conic to its apex: a conic that is to go through a point of one of its legs meets it only as full as its triangle, where it is no curve any more but its two legs. A conic left free to come that near to its legs stays.

This is asked of an edit alone, because only an edit can be refused. What the user drags or what the model moves goes on:

| What takes the entity to nothing | What happens |
|---|---|
| an edit: a relation, a value, a merge, a tool | refused, the sketch stays as it was |
| the preview of an edit | refused in the same way, so that it shows what the edit would do |
| an edit, but the entity had no size before it either | taken: the edit takes nothing from it, and it may be the one that gives it a size again |
| an edit that brings an entity without a size with it | as before: refused where the points of the entity are the same, else taken |
| a drag, and the edit that ends it | taken: the pointer put it there (10), and the next step of the drag takes it back |
| undo and redo | taken: they bring back a sketch, and solve nothing |
| a sketch that is opened | opened as it was saved, so that it can be repaired |
| a regeneration: a source of a derivation moves, a variable changes an expression, a pattern varies a dimension | goes on with the entity without a size; what needs the entity fails there and says so: a feature, or a constraint that takes the direction of a line (`Constraint::directions`), with those that hold its length at nothing |
| an entity of a derivation, a copy or an instance | not asked: it has the size of what it follows, which is asked itself where it is of the user |

**What a refusal names.** The user sees the sketch before the edit, so a refusal names what is in that one:

| What contradicts the rest | What the refusal names |
|---|---|
| a constraint of the sketch, or one the edit adds as such | that constraint and those of the sketch it contradicts, asked as in 5 and 11 (`Overconstrained`); the UI calls one that is not there "the new constraint" |
| a constraint a tool made in this edit, e.g. the one that keeps an extended line on its target, or the step of a changed pattern | the constraints of the sketch it depends on, asked as in 5 and 11 (`Against`) |
| the same, but no constraint of the sketch is found | the constraint of the tool, as in the first case |

**Starting again (7, 8 and 9).** One list and one rule for all. What a solution turned over is counted: every curve on another side, every cut corner that is not on its side or whose cut is gone, and every conic on the other side of its chord, and before all of these every entity that has vanished in it, as an edit with such a solution is refused. If there is none and the solution is the closest one, not one that was followed, it is taken. Otherwise the starts of 7 are tried in their order, those that bend a conic and put one back last, and after them the two of 8, until one gives such a solution. If none does, the first of the best is taken: the one in which the fewest entities vanish, of these the one with the fewest curves and corners turned over, of these with the fewest conics, as the apex has to change its side where the leg that a tangency holds turns past the chord, and of these one that did not have to be followed, as the way deforms what it carries. The corners come last, as what hangs on a curve turns along with the corners in it, so a drawing on an edge that turned stays as it was drawn; a corner still turned over after that is cut anew in the best solution so far. As long as nothing was found, a start in which the constraints contradict each other (5) is left out; the starts of 8 begin at a solution, which shows that they do not. A drag tries the starts of 8 alone.

## Cases

| The direct solve | Little is left of | What is taken |
|---|---|---|
| does not reach its target or lies farther away than the linear resolution, but the constraints hold within the resolution as it is, and nothing is dragged | – | the sketch as it stands (1) |
| finds a solution | nothing | the direct solution |
| finds a solution | only sizes the constraints determine in the direction they have now | the direct solution |
| finds a solution | a size that could be longer | the solution that is followed, if fewer entities vanish in it; else the direct one |
| finds none | – | `Overconstrained` with the constraints in conflict, if some contradict each other (5) |
| finds none | – | else the solution that is followed; if there is none either, the error of the direct solve |
| finds a solution, or none, or has to be followed | curves leave others to another side than before, or cut corners or conics are turned over, or nothing | of it and the solutions from the starts of 7 and 8 the best (see **Starting again**); from every start the cases above apply again |
| of a drag | nothing, and nothing is turned over | what the direct solve gives: a step of the pointer is short, and the next one goes on from it |
| of a drag | something, or something is turned over that the starts of 8 do not turn back | the solution at the end of the way of the pointer in short steps, if it loses less (10) |
| finds none of a drag, or one farther from the pointer than before, or one that is a trap (10) | – | the solution as far along the way of the pointer as there is one; if there is none at the first 64th, the sketch stays |
| finds a solution, of a drag as well | a circle, whose radius is below 0 | the circle of that size, touched from the other side, if it fulfils the constraints so; else the circle would degenerate |
| of a drag, and the way of the pointer in short steps loses as much | something, or something is turned over: the pointer takes it through nothing itself (10) | what the direct solve gives |
| finds a solution, of a drag as well | the opening angle of an arc is that of the rest of the circle: its middle lies on the other part | the solution from the same start with the arc run the other way, else from the solution itself; if the angle does not hold on the arc as drawn there either, `NotConverged` with the angle |
| finds a solution, of a drag as well | the arc of the step of a circular pattern runs the other way than before the change, seen along the axis it lies about (a point of the arc that is new in it is taken where the solve starts): its middle lies on the other part of the circle, and the instances lie in the sense it had | the solution from there with the instances in the sense the arc has now, else from the same start; if the arc turns once more, `NotConverged` with the step |
| finds one of a drag | cut corners are turned over | the same, with the starts of 8 alone |
| finds a solution, of a drag as well, and none of the starts a better one | a conic without a curve: its shoulder lies on the chord, on the apex or beyond, its triangle is flat, or it turns back from a leg within a thousandth of its parameter | none: the conic would degenerate, also one that is new in the edit; a drag goes as far as there is one |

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

## Degrees of freedom

What a sketch can still do is read from the derivatives of its constraints at the solution (`Matrix::freedom`). Every constraint measures a length, every unknown is one, and a constraint that changes by more than its points move is divided by that. So a derivative says how far a constraint is off when a point moves by a millimetre. A constraint holds within the constraint resolution of 1e-6 mm, so what can go a millimetre, with the other points following as well as they can, while no constraint is off by more, is free. This one bound is used wherever it is asked what can move or which constraint is redundant (`ANALYSIS_RATIO`). It takes no scale from the sketch, so what one part of it can do does not depend on what else is drawn.

At a position where the constraints are special the count is that of the derivatives there, which can be more than what a drag shows:

| Position | Derivatives | Count | A drag |
|---|---|---|---|
| a point on a line, at a distance from another point that is its distance from the line, and the solve came to it from beside | the solve stops a little off the only place, and the two constraints differ by more than the bound (levers up to 5 m) | held | does not move |
| the same, drawn or dimensioned at that place to the last digit | the same twice | free along the line, and one of the two redundant | does not move farther than the square leaves it: 0.01 mm at 40 mm |
| a line of nearly no length (below 0.0001 mm) that others are measured from | below the bound for what lies 100 mm away | free | moves |

The second row counts more than a drag shows. To tell it from a constraint that is there twice, every free direction would have to be followed to second order wherever a constraint is redundant, which about every second sketch with patterns and mirrored entities has. It needs a place met to the last digit; a solve that has anything to do ends beside it.

From the same directions the analysis tells the curves a point is held on (`SketchAnalysis::held_on`): those a constraint names with it, and every line, arc and circle under it that no free direction takes away from it, e.g. the line a spline is tangent to at its end, for the handle there. Such a curve goes with the point, so it lies under the pointer wherever that drags the point. The application offers none of them to a dragged point: it would stick to the curve until the pointer is seven pixels away, jump, and stick again, and letting go would add a relation that says nothing. Only curves that share an equation with the point are asked, so a point that slides along a fixed line for another reason is offered that line.

In the same way it tells which points of a planar sketch are level (`SketchAnalysis::level_with`): those with the same x, or the same y, whose difference no free direction changes, e.g. the ends of a horizontal line and everything a chain of such relations puts at one height. Here as well only points that share an equation are asked. A dragged point is not offered the alignment with one that is level with it already: the line through that point goes along with the drag, and the point would stick to it as to a curve that holds it. The other axis stays on offer.

## What it costs

- **Where enough is left of every size:** the sizes of the entities are compared before and after, O(entities). The result is that of the direct solve to the bit.
- **Where little is left of one, or the direct solve fails:** one decomposition of the rows to tell what could be longer or is in conflict. The common failure, a second dimension on what has one, ends there.
- **Where the solution is followed:** up to twice the steps of a followed solution, with four further unknowns per group of points (seven in space). The motion of a group enters every row of its points, so the system is dense.
- **Per opening angle of an arc and per step of a circular pattern:** the angle of the arc as it came to lie, O(1). Where it is that of the rest of the circle or the step runs the other way, up to two solves more.
- **Where a corner was cut:** which corners were is told from the constraints and the entities, O(constraints + entities · log entities), at every solve. Where one is not on its side, the solve is done again, up to six times, in a drag up to twice.
- **Per edit, for 11:** the sizes in the working copy and in the solution, 3 to 5 % of an edit of 12 to 80 rectangles. Only where one is lost, two evaluations and a decomposition of the rows it depends on, for the names.
- **Per step of a drag, for 10:** the sizes, the sides of the curves that moved and the cut corners are compared before and after, about a tenth of the step for 200 rectangles. Where something is lost, one solve per part of the way, 16 as a rule and three times 64 at most, once.
- **Per relation of 7 at a point on both curves:** the point and the directions of the curves there, in the solution and before the change. Only where one changed its side, or no solution was found, is the solve done again, up to four times, and up to four times more where a conic is turned over still. As long as nothing was found, a start in which the constraints contradict each other (5) is left out, at the cost of that question: of 500 lines in 50 rows on an edge that turns by 20° with a far end held, the refusal takes 134 instead of 274 ms, and by 170° 212 instead of 495 ms; with every third corner chamfered 577 instead of 941 ms and 804 instead of 1962 ms. The starts for cut corners cost a refusal nothing, as they begin at a solution. An unchanged sketch and one whose curves keep their sides cost the same as without the rule; 50 instances of 20 lines on an edge that turns by 170° take 1.5 instead of 0.5 ms, with a line on from every instance 10.6 instead of 3.5 ms (2026-12-24).

## Not included

- A contradiction only among constraints that do not hold at the start is not told by 5. It is followed first and fails after that.
- A spline or a text that is drawn together is not seen as vanishing.
- Where a chain hangs on two curves of the model that move differently, its lines and arcs go along with the one it is reached from first, and the solve does the rest. A curve may be left on another side then, where no start leads to a solution without that.
