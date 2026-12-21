# Overlapping faces

If faces of two bodies lie in the same place, the depth buffer decides randomly pixel by pixel which one is visible: the meshes of the two faces differ from each other by rounding, and on curved surfaces by their chord error. The image then shows noise or patches of one face in the other. Examples: the end of a cylinder on the sheet up to which it was extruded; a sheet lying on the face of a solid; a body copied to its own place.

This document specifies what the viewer shows at such places and how it recognizes them. It applies to the shaded faces of the active view, in their looks and in an analysis.

## Rule

**Of the faces that overlap at a pixel, the image shows exactly one body: in stripes alternately the first and the last, the stripes of the last darkened.**

The terms of the rule:

- **Depth of a surface:** The surfaces are compared, not their meshes. The depth of a fragment is that of its point on the triangle, corrected by the sag of the surface above the triangle along the view ray (see "Detection"). Two meshes of the same surface thus have almost the same depth at every pixel, however coarse they are.
- **Overlapping:** A fragment lies on the nearest surface of the pixel if its depth deviates from that depth by no more than both depths are uncertain: by the rounding of the depths and by the error of the correction of both fragments. A planar triangle has no sag and no error of the correction; for planar faces the rounding remains. The comparison holds in both directions: what lies farther in front of the nearest surface does not lie on it either (this only occurs at the edge of a triangle that does not hit the center of the pixel).
- **Participants:** the fragments that the pass of the opaque faces draws: not clipped away, no glass.
- **First and last body:** The bodies are numbered in the order of the view. The first is the one with the smallest number among those that overlap at the pixel, the last the one with the largest. A cap (the back side of a solid, seen through the section) has the number 0: it stands for the material in front of this back side and thus lies in front of everything that lies on it.
- **Stripes:** at 45° in the image, fixed to the window, `OVERLAP_STRIPE_PIXELS` wide. Each body appears in its look with its highlight. The stripes of the last are darker by `OVERLAP_SHADE`, so that the hatching is visible even when both bodies have the same look.

## Visibility before the depth test

The depth, overlap and shading passes must agree on which sides of a Face can be visible. The polygon offset that keeps Edges visible depends on the screen slope of each triangle. At a thin rim it can move a steep triangle of the outer Surface behind the reverse side of an inner wall. A depth comparison alone cannot establish visibility there.

| Fragment | Treatment after clipping |
|---|---|
| Front of a Face or either side of a sheet | Keep for the material test |
| Back of an uncut solid in an opaque view | Discard before it contributes depth or colour |
| Back of a sectioned solid | Keep for the cap test |
| Back of a solid in a view with transmission | Keep for the material and cap tests as an opaque wall may be visible through a transparent Face |

The test uses the triangle winding and the sheet flag already present per slot. It adds constant work per fragment and requires no additional buffer.

## Cases

All cases follow from the rule; none has a decision of its own in the code.

| What overlaps at the pixel | First / last | Image |
|---|---|---|
| faces of one body (also front and back of a thin wall) | the same | as without the rule: the depth test decides |
| faces of two bodies with different looks | the two | stripes in both looks, those of the last darker |
| faces of two bodies with the same look | the two | stripes of the same look, light and dark |
| faces of three or more bodies | the one with the smallest and the one with the largest number | stripes of these two; the ones in between are not visible |
| cap and faces of other bodies | cap (0) / a body | only the cap: it is the first and is not replaced in any stripe |
| caps of two bodies | both 0 | cap, as without the rule |
| glass on an opaque face or on glass | does not participate | as without the rule: glass lies over the image behind it |
| two surfaces that intersect | overlapping along the intersection curve, thinner than a pixel | nothing visible: who is shown at such a pixel does not change the image |

The cap is not replaced in any stripe because it is not "one body of two" but lies in front: the rule shows the first and the last only if the first is not a cap. That is the only distinction, and it follows from the number 0.

## Detection

The viewer computes only on screen; it does not know and does not ask which faces have the same surface. It detects the places in two passes before shading, both over the faces of the view, at full resolution:

1. **Nearest surface:** For each pixel the smallest depth of a surface among the participants and the error of its correction.
2. **Numbers:** For each pixel the smallest and the largest number among the participants that lie on the nearest surface.

The pass of the faces reads both: a fragment lying on the nearest surface is drawn only if its body is the one the stripe shows.

**Sag and correction:** The vertices of a triangle lie on the surface, its sides are chords. The sag of a side from corner i to j follows from its ends and the normals there: s = e · (n_j − n_i) / 8 with e = p_j − p_i, positive where the surface lies above the chord toward the normal (for a circular arc exact up to an error of third order in the angle of the side). Above the triangle, in barycentric coordinates, the surface lies h = 4 · (s₀₁ b₀ b₁ + s₁₂ b₁ b₂ + s₂₀ b₂ b₀) above the plane; this is exact for every quadratic surface through the corners. Along the view ray that is h / (n · w) with the normal n at the fragment and the direction w to the viewer. The viewer computes the three sags once per triangle from the mesh the kernel delivers and puts them into the vertex data.

**Depth from the position:** The depth of the point is computed from its position, not read from the fragment. The depth of the fragment contains the polygon offset of its pass, and that grows with the slope of the triangle: two meshes of the same surface would get different offsets, more than the correction compensates.

**Error of the correction:** `SAG_MODEL_ERROR` times the largest sag of the triangle, along the ray. Measured, two different meshes of a ruled surface agree after the correction to 3 to 9% of their distance without correction (sides up to 18° angle).

**Seen edge-on:** Where the surface lies almost in the viewing direction, h / (n · w) grows beyond all bounds and the ray no longer meets the surface where the first-order model expects it. The correction uses at least `SAG_MIN_FACING` for |n · w|.

## Limits

- **Thinner than the uncertainty:** Two different surfaces that lie closer together than the uncertainty of their depths count as overlapping. For planar faces that is about 30 steps of the depth buffer (for a model of 300 mm about one micrometer), for curved ones an eighth of the sag of both meshes, i.e. a fraction of a pixel, as long as the meshes fit the view.
- **At the silhouette:** Within the last degrees before the silhouette of a curved surface (|n · w| < `SAG_MIN_FACING`), two meshes of the same surface can differ by more than the correction compensates. A narrow rim without stripes can remain there.
- **More than 2047 bodies:** The numbers run from 1 to 2047 and then start over (the passes hold them in half precision). Two bodies with the same number are treated as one.
- **Simple shading:** As long as the programs are being compiled, the viewer draws the faces without the rule.
- **Ghost of the preview:** The translucent ghost of a change lies over the image and does not participate.

## Where it is in the code

- `scene/face-corners.ts`: the sags per side of a triangle in the vertex data (`expandFaceCorners`).
- `scene/view-geometry.ts`: the number of the body per face (`bodyNumber`) in the state of its slot.
- `render/shaders/overlap.ts`: the depth of a surface (`SURFACE_DEPTH`), when two overlap (`ON_NEAREST`) and what a pass shows of it (`FACE_OVERLAP`).
- `render/shaders/overlap-passes.ts` and `render/face-overlap.ts`: the two passes (`FaceOverlap.prepare`).
- `render/shaders/surface.ts`, `render/shaders/analysis.ts`: the passes that shade the faces apply `FACE_OVERLAP`.

## Cost

Only for views with faces of at least two bodies: two more passes over the faces per frame (without shading) and two textures of the size of the drawing buffer (two 32-bit floats and two 16-bit floats per pixel, plus the depth buffer of the first pass). A view with one body draws as before. The sags cost every view 12 bytes per corner of a triangle (76 instead of 64).

## Constants

| Name | Value | Meaning |
|---|---|---|
| `OVERLAP_STRIPE_PIXELS` | 4 | width of a stripe in CSS pixels: wide enough that the look can be recognized in a stripe, narrow enough that even a small place shows several stripes |
| `OVERLAP_SHADE` | 0.7 | factor on the light of the stripes of the last body: dark enough that the stripes are visible with the same look, light enough that the look of the last body remains recognizable |
| `SAG_MODEL_ERROR` | 1/8 | error of the correction as a share of the largest sag of a triangle: above the measured 9% |
| `SAG_MIN_FACING` | 1/8 | smallest \|n · w\| of the correction, about 83° to the viewing direction |
| `OVERLAP_DEPTH_STEPS` | 32 steps of the depth buffer | rounding of the depths of two meshes from single-precision points and their interpolation |
| `BODY_NUMBERS` | 2047 | numbers that a 16-bit float holds exactly, without the 0 of the cap |
