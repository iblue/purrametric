// GLSL of the two passes that find, for every pixel, the faces of different bodies that lie on each other (see
// `FACE_OVERLAP`): the nearest surface among the faces, and the first and the last body on it.
import { HEADER, SECTION, SECTION_CAP, TABLE_TEXEL } from './common';
import { LOOK_TABLE } from './looks';
import { ON_NEAREST, SURFACE_DEPTH } from './overlap';
import { GLASS_SELECTION, QUADRATIC_NORMAL, SURFACE_INPUTS } from './surface';

/**
 * The start of both passes: the fragments that take part are those the opaque pass of the shading draws, not cut away
 * and no glass (told only with `uGlassShown`, see `GLASS_SELECTION`).
 */
const PARTICIPANT = `${HEADER}
${QUADRATIC_NORMAL}
${TABLE_TEXEL}
${LOOK_TABLE}
${SURFACE_INPUTS}
${SECTION}
${SECTION_CAP}
${GLASS_SELECTION}
${SURFACE_DEPTH}
${ON_NEAREST}
uniform bool uGlassShown;
bool takesPart(float depthChange) {
  if (cutAway(vWorld)) return false;
  return uGlassShown ? !drawnAsGlass(vLook, vFlags, depthChange) : !hiddenInterior(vFlags);
}
vec2 ownDepth() {
  vec3 normal = normalize(quadraticNormal(vNormal, vSide0, vSide1, vSide2, vBarycentric));
  return surfaceDepth(vWorld, normal, vSag, vBarycentric);
}
`;

/**
 * The fragment shader of the pass of the nearest surface, on the vertices of `SURFACE_VERTEX`: the `surfaceDepth` of
 * the fragment as its colour (two floats) and its depth as that of the fragment, so that the depth test keeps the
 * nearest surface of every pixel.
 */
export const OVERLAP_NEAREST_FRAGMENT = `${PARTICIPANT}
out vec2 outNearest;
void main() {
  float depthChange = depthStep();
  if (!takesPart(depthChange)) discard;
  outNearest = ownDepth();
  gl_FragDepth = clamp(outNearest.x, 0.0, 1.0);
}
`;

/**
 * The fragment shader of the pass of the bodies, on the vertices of `SURFACE_VERTEX`: for a fragment on the nearest
 * surface of its pixel (`uOverlapNearest`, the result of the pass before) the number of its body and its negative, of
 * which blending keeps the largest each: the last body and the negative of the first. A cap counts as `CAP_NUMBER`.
 */
export const OVERLAP_BODIES_FRAGMENT = `${PARTICIPANT}
uniform sampler2D uOverlapNearest;
out vec2 outBodies;
void main() {
  float depthChange = depthStep();
  if (!takesPart(depthChange)) discard;
  if (!onNearest(ownDepth(), texelFetch(uOverlapNearest, ivec2(gl_FragCoord.xy), 0).rg)) discard;
  float number = isCap(vFlags) ? CAP_NUMBER : bodyNumber(vFlags);
  outBodies = vec2(number, -number);
}
`;
