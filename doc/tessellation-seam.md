# The seam of a strip in the tessellation

A face on a surface that is periodic in one direction (the mantle of a cylinder, a cone, a torus, a sphere around its axis) may have loops that wind around the surface. In the parameter plane such a face is a strip without end along the period; the tessellation cuts it open along one line across it, u = a (or v = a), the **seam**, and triangulates the band between the seam and its copy one period on. The meshes of the two copies of the seam share their points, so that the mesh closes ([tessellate.rs](../kernel/crates/analysis/src/tessellate.rs), step 2); the STL export takes the two copies as one point of the file ([stl-export.md](stl-export.md)).

## Rule

**The seam is a line across the strip that crosses every loop only on its lanes or on a side along a pole, a winding loop an odd number of times and a closed loop an even number of times; of the lines between the coordinates of the samples, the one with the fewest crossings in all, and only where none serves, one that runs along a lane. Every loop is cut at every crossing, every piece between two crossings is moved by whole periods into the band, and the band is the polygons that all pieces form when they are joined along the two copies of the seam.** Where no loop closes the strip across it (a band that reaches an end of the surface), a side along that end of the domain closes it.

The parity is topology: a line across the strip crosses a loop that winds once around the surface an odd number of times and a closed loop an even number of times, wherever it goes. A line that runs between the coordinates of all samples (the middle of a gap between them) crosses every polyline at chords only, never at a sample, so such a line exists for every valid face; the fewest crossings keep the band in few pieces.

A crossing is one cut. A polyline that reaches the line at a sample is cut at that sample; one that runs along the line (only where no other line serves) is cut once, at the first sample on the line. A crossing on a side along a pole gets a point of its own there.

## Cases

| Face | Crossings of the seam | Before | Now |
|---|---|---|---|
| band between two circles of a cylinder | each circle once | one point on the seam per winding loop | the same: each loop one piece from the seam to its copy |
| band with holes that leave a line free | each winding loop once, no hole | clear line preferred | the same: fewest crossings |
| band whose holes cover every line across (windows in rows) | each winding loop once, a hole twice | the holes cut, the winding loops not | the same, by one rule |
| a groove that runs out of a cylinder face across its boundary (a thread that ends at the end of a cylinder) | the winding loop with the groove 9 or 11 times | **panic**: no line crosses the winding loop once | the winding loop cut at every crossing, its pieces joined along the seam |
| loop through a pole crossed on its side along the pole | once, on the pole side | a point on the pole side for a winding loop; refused for a closed loop | a point on the pole side for any loop |
| polylines that do not mark their sides along a pole (the lune of the tests) | only along a meridian | along a lane, as the last resort | the same |
| band open on one side (a blend whose seam runs around its cross section) | the winding loop on the other side | a side along the end of the domain | the same, where the line ends without a loop |

## Cost

The search tries the preferred line, the middles of the gaps between the coordinates of the samples (widest first) and the coordinates themselves, each in O(samples); it stops at the first line that crosses every winding loop once and no closed loop, which is nearly every face. Only a face that no such line serves (holes in rows, a groove that runs out across a winding loop) tries all lines: O(samples²).
