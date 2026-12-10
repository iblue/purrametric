// GLSL of flat-coloured geometry: regions and base planes as translucent fills, each object coloured by its emphasis;
// the background gradient; and an image laid over the viewport. Lines have their own shader.
import { EMPHASIS_LEVELS } from '../../emphasis';
import { ATTRIBUTES, HEADER, PLACED_STATE, PLACEMENT, SECTION, SLOT_STATE } from './common';

/** The vertex shader of flat geometry: the colour by the object's emphasis, placed as its instance is. */
export const FLAT_VERTEX = `${HEADER}
${ATTRIBUTES}
${SLOT_STATE}
${PLACEMENT}
${PLACED_STATE}
const int EMPHASIS_LEVELS = ${EMPHASIS_LEVELS};
uniform mat4 uViewProjection;
uniform vec4 uColors[EMPHASIS_LEVELS];
flat out vec4 vColor;
out vec3 vWorld;
void main() {
  vColor = uColors[placedState(aSlot).x];
  vWorld = placed(aPosition);
  gl_Position = uViewProjection * vec4(vWorld, 1.0);
}
`;

/** The fragment shader of flat geometry. */
export const FLAT_FRAGMENT = `${HEADER}
${SECTION}
flat in vec4 vColor;
in vec3 vWorld;
out vec4 outColor;
void main() {
  if (cutAway(vWorld)) discard;
  outColor = vColor;
}
`;

/** The background: a vertical gradient between two sRGB colours, as a CSS gradient blends them. */
export const BACKGROUND_FRAGMENT = `${HEADER}
uniform vec3 uTop;
uniform vec3 uBottom;
uniform float uHeight;
out vec4 outColor;
void main() { outColor = vec4(mix(uBottom, uTop, gl_FragCoord.y / uHeight), 1.0); }
`;

/**
 * An image laid over the viewport, on the vertices of `FULLSCREEN_VERTEX`: the colour of `uImage` at the pixel's place
 * in the viewport of `uViewport` pixels, opaque (e.g. the backdrop behind the glass of a swatch).
 */
export const IMAGE_FRAGMENT = `${HEADER}
uniform sampler2D uImage;
uniform vec2 uViewport;
out vec4 outColor;
void main() { outColor = vec4(texture(uImage, gl_FragCoord.xy / uViewport).rgb, 1.0); }
`;
