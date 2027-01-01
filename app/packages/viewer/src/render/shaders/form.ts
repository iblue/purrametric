// GLSL of a restrained shading for faces coloured flatly by an analysis, so that their form stays readable.
import { VIEW_LIGHT } from './common';

/**
 * `formShade(n, least)` is the factor on the colour of a face with the unit normal `n` in view coordinates: 1 where it
 * faces the light of the view, falling evenly to `least` where it faces away from it.
 */
export const FORM_SHADE = `
${VIEW_LIGHT}
float formShade(vec3 n, float least) {
  return mix(least, 1.0, 0.5 + 0.5 * dot(n, normalize(VIEW_LIGHT)));
}
`;
