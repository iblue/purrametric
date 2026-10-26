// GLSL of flat-coloured geometry: edges and borders as lines, regions and base planes as translucent fills, each
// object coloured by its emphasis; and the background gradient.
import { EMPHASIS_LEVELS } from '../../emphasis';
import { ATTRIBUTES, HEADER, SLOT_STATE } from './common';

/**
 * The vertex shader of flat geometry: the colour by the object's emphasis, and the position pulled towards the viewer by
 * `uPull` (a share of the depth range), so that lines on faces are drawn over them.
 */
export const FLAT_VERTEX = `${HEADER}
${ATTRIBUTES}
${SLOT_STATE}
const int EMPHASIS_LEVELS = ${EMPHASIS_LEVELS};
uniform mat4 uViewProjection;
uniform vec4 uColors[EMPHASIS_LEVELS];
uniform float uPull;
flat out vec4 vColor;
void main() {
  vColor = uColors[slotState(aSlot).x];
  gl_Position = uViewProjection * vec4(aPosition, 1.0);
  gl_Position.z -= uPull * gl_Position.w;
}
`;

/** The fragment shader of flat geometry. */
export const FLAT_FRAGMENT = `${HEADER}
flat in vec4 vColor;
out vec4 outColor;
void main() { outColor = vColor; }
`;

/** The background: a vertical gradient between two sRGB colours, as a CSS gradient blends them. */
export const BACKGROUND_FRAGMENT = `${HEADER}
uniform vec3 uTop;
uniform vec3 uBottom;
uniform float uHeight;
out vec4 outColor;
void main() { outColor = vec4(mix(uBottom, uTop, gl_FragCoord.y / uHeight), 1.0); }
`;
