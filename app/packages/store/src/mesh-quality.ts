// The quality of the meshes the store asks the kernel for, derived from the view: the chord as a number of CSS pixels
// at the size of a pixel on the model, put on a ladder of powers of two so that a small change of the zoom keeps the
// quality the kernel has tessellated at. The UI computes nothing of the model here, only the screen: the size of a
// pixel comes from the camera of the viewer.
import type { MeshQualityView } from '@purrametric/protocol';

/**
 * The chord of the views at rest, in CSS pixels: half a pixel, so that neither facets nor chords of edges are seen,
 * the finest a screen shows.
 */
export const FINE_PIXELS = 0.5;

/**
 * The chord of a preview while the user drags a value, in CSS pixels: a few pixels, which a surface in motion still
 * reads as smooth (the renderer interpolates its normals), while the kernel tessellates a fraction of the triangles,
 * so that the preview follows the pointer. After the drag the preview is asked for once more at `FINE_PIXELS`.
 */
export const DRAG_PIXELS = 4;

/**
 * The angle of the meshes at rest, in rad: about 11°, at least 32 segments to a circle, however small it is on the
 * screen; with the quadratic interpolation of the normals in the renderer, faces shade smoothly. It is the same as
 * the kernel's default angle for requests without a quality (`DISPLAY_ANGLE` of the kernel's API), for the same
 * reason; the two change together. It does not grow with the ladder: the chord already follows the zoom, and the
 * angle bounds what a chord does not, the facets of a circle that is small on the screen.
 */
export const MESH_ANGLE = 0.2;

/**
 * The angle of a preview while the user drags a value, in rad: twice `MESH_ANGLE`, at least 16 segments to a circle. At
 * the coarse chord the angle decides the mesh of a round of a small radius, which it about halves; sixteen segments
 * still read as a circle while the shape moves, and the fine preview after the drag restores the finer angle.
 */
export const DRAG_MESH_ANGLE = 2 * MESH_ANGLE;

/**
 * The ratio between neighbouring steps of the ladder of chords: a zoom by less than this keeps the step, so that the
 * kernel does not tessellate anew at every movement of the wheel, and the chord is at most this much finer than the
 * view needs. Two, so that the steps are powers of two of a millimetre, exact in binary floating point.
 */
export const LADDER_FACTOR = 2;

/**
 * The finest chord the store asks for, in mm: 2⁻¹⁰ mm, about a micrometre. The camera shows at least a micrometre
 * (its smallest visible height), a tenth of the finest feature a part has, so half a pixel there would ask for chords
 * of a nanometre, which no screen shows and which would only fill the meshes to their limit; a micrometre is a tenth
 * of that finest feature and still 100 times the linear resolution of the kernel (10⁻⁵ mm), so the meshes stay well
 * above the noise of the geometry.
 */
export const FINEST_CHORD = 2 ** -10;

/**
 * The step of the ladder for a chord: the largest power of `LADDER_FACTOR` (of a millimetre) not above it, and not
 * below `FINEST_CHORD`.
 *
 * # Preconditions
 * `chord` is positive and finite.
 */
export function ladderChord(chord: number): number {
  if (!(chord > 0 && Number.isFinite(chord))) {
    throw new Error(`a chord is positive and finite, got ${chord}`);
  }
  let step = LADDER_FACTOR ** Math.floor(Math.log(chord) / Math.log(LADDER_FACTOR));
  // The logarithm may round across a step; the steps are exact, so compare with them.
  if (step > chord) {
    step /= LADDER_FACTOR;
  } else if (step * LADDER_FACTOR <= chord) {
    step *= LADDER_FACTOR;
  }
  return Math.max(step, FINEST_CHORD);
}

/**
 * How much finer the chords are while the surfaces are judged by lines laid over them (contour lines, zebra stripes): a
 * line of equal height moves on the screen by the error of the height over the slope of the surface, so that on a flat
 * place an error far below a pixel bends it by many. Four, as a quarter of the chord halves the sides of the triangles:
 * at most about four times the triangles, on faces curved in both directions.
 */
export const JUDGED_REFINEMENT = 4;

/** The chord for a pixel of `pixel` mm on the model, `pixels` pixels long, finer where the surfaces are judged. */
function chordFor(pixel: number, pixels: number, judged: boolean): number {
  return ladderChord((pixel * pixels) / (judged ? JUDGED_REFINEMENT : 1));
}

/**
 * The quality of the views at rest for a pixel of `pixel` mm on the model: half a pixel, on the ladder; finer by
 * `JUDGED_REFINEMENT` where the surfaces are `judged` by lines over them.
 *
 * # Preconditions
 * `pixel` is positive and finite.
 */
export function fineQuality(pixel: number, judged = false): MeshQualityView {
  return { chord: chordFor(pixel, FINE_PIXELS, judged), angle: MESH_ANGLE };
}

/**
 * The quality of a preview while a value is dragged, for a pixel of `pixel` mm on the model; finer by
 * `JUDGED_REFINEMENT` where the surfaces are `judged` by lines over them.
 *
 * # Preconditions
 * `pixel` is positive and finite.
 */
export function dragQuality(pixel: number, judged = false): MeshQualityView {
  return { chord: chordFor(pixel, DRAG_PIXELS, judged), angle: DRAG_MESH_ANGLE };
}
