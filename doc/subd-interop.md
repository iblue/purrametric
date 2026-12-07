# SubD interoperation

The result of the tests of section 11.1 of [subd.md](subd.md): Bodies made from cages meet the other features of the kernel. The cases are written by `pm-testing subd interop/<row>/<case>` (`crates/testing/src/subd_interop/`), the part tests are under `kernel/parts/subd/interop/`, and the numbers of their results are checked against estimates the kernel does not make in `crates/testing/tests/subd_interop.rs` and `subd_interop_evaluate.rs`.

## The cages

| Cage | Body | What it has |
|---|---|---|
| pebble | solid of 12 × 9 × 7 mm: a box of 3 × 3 × 3 faces | eight corners of valence 3, two vertices of valence 5 and two more of valence 3 on its top (one turned edge), the loop of edges at the first level above the bottom pushed out into a ridge and creased |
| saddle | sheet of 12 × 12 mm: a grid of 4 × 4 faces at the heights z = 2.2 · x · y / 36 | a boundary, one turned inner edge: vertices of valence 5 and 3 beside caps |
| barrel | sheet: a tube of 8 × 3 faces about the z axis, narrower in the middle | two boundary loops, each one ring Edge |

## How a result is judged

A result builds and is valid (the part test checks it), and its numbers agree with an estimate: a column integration of the fine mesh of the cage for volumes and areas of what a tool cuts, closed forms for the tools, and what a feature promises (the area of a disc, the volume of a bore). A failure is recorded as expected where the other feature has a documented limit (the code and the place of the documentation are in the table); a result the kernel gets wrong is a bug of the kernel and has no part test.

## The rows

| Row | Part tests | Result | Estimate |
|---|---|---|---|
| Boolean | `boolean/pebble-{united-with,cut-by,intersected-with}-{a-box,a-cylinder,a-sphere}` | builds, nine cases, one Body each, genus 1 for the bore | inclusion–exclusion with the common volume of a column integration of the mesh of the pebble, within 1% |
| Boolean | `boolean/block-cut-by-the-saddle` | builds: the part of the block above the sheet | integral of the height of the block over the mesh of the sheet |
| Fillet, Chamfer | `fillet/edge-of-a-cut-of-the-pebble`, `chamfer/edge-of-a-cut-of-the-pebble` | build: the Edges between the planar Face of a cut and Faces of the cage, propagated round the loop | removed volume 1.29 and 3.11 mm³ against 1.25 and 3.1 from the angle (103°) and the length (40 mm) of the loop |
| Fillet, Chamfer | `fillet/crease-of-the-pebble`, `chamfer/crease-of-the-pebble` | expected failure `Operation.Blend.TooBig` (without propagation `NoCap`): the crease passes Vertices where both Faces end and continue across smooth Edges | documented limit of the blend at a joint whose supports change across smooth Edges (blend-joint, proposal S2) |
| Hollow | `hollow/pebble-open-at-a-cut` | expected failure `Operation.Offset.VertexSplits` at a Vertex of four Faces on the crease (two tangent pairs) | documented code of the offset; the Faces are tangent, so the failure is the rule of the Vertex, not a change of topology |
| Thicken | `thicken/saddle-sheet` | builds, a solid of 124 Faces (48 + 48 + 28 sides, lofts between the boundary of the sheet and of its offset) in 0.2 s; the check for folds of the 76 Faces that can fold takes 12 ms | volume 150.15 mm³ from A t + K t³ / 3 (Steiner, H ≈ 0), within 10% of area × thickness; area 351.27 mm² from the sheet, its offset and the length of the boundary times the thickness |
| Offset Surface | `offset-surface/saddle-sheet` | builds, same topology | area falls 1.10 mm²: d² ∫K dA = 1.5² · 0.49 |
| Trim Surface | `trim-surface/saddle-at-a-plane`, `trim-surface/saddle-at-a-cylinder` | build (the plane crosses the cells of the grid; the cylinder stays) | area of the mesh over x ≥ 0.7, and inside the cylinder, within 1% |
| Trim Surface | the plane x = 0 along the Edges of the grid | `Operation.Boolean.NotDividing`: kernel bug (the plane divides the sheet), no part test | |
| Extend Surface | `extend-surface/saddle-rim` | expected failure `Operation.Extend.SurfaceEnds` (`Folds`): the regular range of the extension of the NURBS patches is 0 at their boundary sides | limit of the extension of a NURBS beyond its knots |
| Knit | `knit/barrel-closed-by-two-planar-surfaces` | builds: Faces 3, Edges 2, one solid | volume of the mesh and the polygon of the top ring within 1% |
| meowNURBS | `meownurbs/saddle-hole-filled-g1`, `…-g2` | build | area of the fill = area of the deleted Face, 2.46 mm² |
| Delete Face | `delete-face/pebble-without-a-top-face` | builds: a sheet with a hole | area less that of the Face |
| Delete Face | `delete-face/pebble-patched-across-a-cap` | expected failure `Operation.Patch.DoesNotClose` | documented: tangent neighbours meet in no point |
| Extrude | `extrude/pebble-up-to-its-top-face` | builds: a cylinder ending on the Face | π r² · height of the mesh above the axis, 2.747 mm³ |
| Loft | `loft/barrel-rim-to-a-circle` | builds: a sheet from the ring Edge to a circle | frustum 139 mm² |
| Surface Sketch | `surface-sketch/saddle-across-smooth-edges` | builds on five Faces joined by smooth Edges; a set closing around a vertex of valence other than 4 is refused (`NoFlattening`), one mixing flat patches and caps too (`DevelopmentsDoNotFit`), without a feature | |
| Split Line | `split-line/saddle-split-by-a-circle` | builds, the two pieces of the disc deleted (a part that ends in a Split Line has Faces side by side on one surface, which the check of the runner refuses) | the sheet loses π r² = 0.785 mm² |
| Hole | `hole/pebble-from-a-sketch-above` | builds | bore π r² (d + r / 3 tan 59°) = 23.70 mm³; removed 23.69 |
| Mirror | `mirror/pebble-beside-its-image`, `mirror/pebble-united-with-its-image` | build | the union against a column integration of two meshes |
| Pattern | `pattern/pebble-in-a-row` | builds, three Bodies | volumes and centroids; the gap between creases from Measure, 1.84 mm |
| Transform | `transform/pebble-turned`, `transform/pebble-copied-and-turned`, `transform/pebble-translated` | build | the centroid turned, and moved by (3, 2, 1) mm; the volume and the area unchanged |
| Sketch | `sketch/crease-converted-into-a-sketch`, `sketch/crease-pierces-a-plane`, `sketch/circle-dimensioned-to-a-vertex` | build | area of the B-spline of the ridge; two places yielded twice; the cylinder stands at the dimensioned place |
| Evaluate | `subd_interop_evaluate.rs` | mass properties, Measure (distance), curvature, comb and Continuity G1 after a Boolean: pass; zebra stripes are drawn by the UI from the normals of the mesh and are not tested here | angle defect of the mesh; straight and turning stretches of the comb |
| STEP | `subd_interop.rs`, 28 solids of the rows above | write and read back, all agree | counts, volume, area, centroid |
| STEP | `fillet/…`, `chamfer/edge-of-a-cut-of-the-pebble` | `not written: Gap(Edge)`: kernel bug of the writer or of the blend surfaces, no test | |
| Curves into the cage | not covered here | the tools exist in the kernel but have no wire form yet | |
