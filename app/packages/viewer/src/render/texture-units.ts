// The texture units of the passes: each texture a program reads has its own unit, so that no two samplers of
// different types ever refer to the same unit (which WebGL refuses to draw with).

/** The slot states of the drawn objects (an unsigned integer texture). */
export const UNIT_SLOT_STATES = 0;
/** The prefiltered reflections of the studio. */
export const UNIT_SPECULAR = 1;
/** The irradiance of the studio. */
export const UNIT_IRRADIANCE = 2;
/** The table of the specular reflectance. */
export const UNIT_REFLECTANCE_TABLE = 3;
/** The key light's shadow map (a comparing depth texture). */
export const UNIT_SHADOW = 4;
/** The ambient occlusion. */
export const UNIT_OCCLUSION = 5;
/** The holes of the cosmetic threads. */
export const UNIT_THREADS = 6;
/** The look table. */
export const UNIT_LOOKS = 7;
/** The image of the opaque faces behind glass. */
export const UNIT_SCENE = 8;
/** The depth of the nearest glass. */
export const UNIT_NEAR_GLASS = 9;
/** The depth of the nearest back face of glass. */
export const UNIT_BACK_GLASS = 10;
/** The nearest surface among the faces, by which those lying on each other are found. */
export const UNIT_OVERLAP_NEAREST = 11;
/** The first and the last body on the nearest surface. */
export const UNIT_OVERLAP_BODIES = 12;
/** The levels and the first nodes of the triangles of a face analysis (an unsigned integer texture). */
export const UNIT_LATTICE_TRIANGLES = 13;
/** The values at the nodes of a face analysis. */
export const UNIT_LATTICE_NODES = 14;

/**
 * Unbinds textures from their units and leaves unit 0 active.
 *
 * # Cost
 * Two calls per unit.
 */
export function unbindTextures(gl: WebGL2RenderingContext, units: readonly (readonly [number, GLenum])[]): void {
  for (const [unit, target] of units) {
    gl.activeTexture(gl.TEXTURE0 + unit);
    gl.bindTexture(target, null);
  }
  gl.activeTexture(gl.TEXTURE0);
}
