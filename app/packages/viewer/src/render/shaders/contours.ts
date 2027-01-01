// GLSL of lines of equal height along a direction, with what lies under them: the colour of the face's look or bands
// coloured by the height.
import { CONTOUR_BANDS, CONTOUR_DARK_INK, CONTOUR_LIGHT_INK, CONTOUR_INK_LUMINANCE } from '../palette';
import { glslColor, glslRamp, LUMINANCE, OUTPUT, TABLE_TEXEL } from './common';
import { LOOK_TABLE } from './looks';
import { FORM_SHADE } from './form';
import { PATTERN_COVER } from './stripes';

/**
 * The colouring of contour lines (see `analysisFragment`).
 *
 * The height is that of the face's surface on the line of sight, not of the flat triangle, and its change from pixel to
 * pixel follows from the normal, so that the lines run smoothly across the triangles. A line has the same width on the
 * screen wherever it runs, with two limits:
 *
 * - Where the lines would lie closer than twice their width, they become thinner, so that they never cover more than
 *   `MAX_LINE_SHARE` of the surface: a steep wall reads as a tone, in which the stronger lines still stand out.
 * - Where the surface is perpendicular to the direction, the height does not change from pixel to pixel and a line
 *   would widen into a patch: below the rise `uLeastRise` it fades out. A plane perpendicular to the direction has no
 *   line, whatever its height. Around a summit or along a ridge at the height of a line, the line is at most twice its
 *   width.
 */
export const CONTOURS = `
${OUTPUT}
${TABLE_TEXEL}
${LOOK_TABLE}
${LUMINANCE}
${PATTERN_COVER}
${FORM_SHADE}
// The unit direction of the heights in world coordinates, the distance between the lines and the height of the first
// one in millimetres, and how many lines one stronger line stands for (0: none is stronger).
uniform vec3 uAxis;
uniform float uDistance;
uniform float uOffset;
uniform float uStrongEvery;
// The width of a line in device pixels, the size of a device pixel in millimetres, and the least rise of the height from
// one pixel to the next that draws a line, in millimetres.
uniform float uLineWidth;
uniform float uPixel;
uniform float uLeastRise;
// The colour of the lines; without it the dark or the light ink, whichever stands out from the face.
uniform bool uInkChosen;
uniform vec3 uInk;
// Whether bands lie under the lines, and their lowest and highest height from that of the first line.
uniform bool uBanded;
uniform vec2 uHeights;
const vec3 DARK_INK = ${glslColor(CONTOUR_DARK_INK)};
const vec3 LIGHT_INK = ${glslColor(CONTOUR_LIGHT_INK)};
const float INK_LUMINANCE = ${CONTOUR_INK_LUMINANCE.toFixed(4)};
${glslRamp('bandColor', CONTOUR_BANDS)}
// The width of a stronger line in widths of a line: twice, so that it is told from the others at a glance.
const float STRONG_WIDTH = 2.0;
// The largest share of the surface lines cover: half, the tone of lines as wide as the gaps between them.
const float MAX_LINE_SHARE = 0.5;
// The least cosine between the normal and the line of sight, against a division by zero at a silhouette.
const float MIN_FACING = 1e-3;
// The least span of the heights of the bands, against a division by zero on a plane.
const float MIN_SPAN = 1e-9;
// The share of the colour that shows where the face turns away from the light: enough shade to read the form.
const float CONTOUR_LEAST_SHADE = 0.62;
// The share of a pixel covered by lines every repeat, wide pixels wide, for the height x and its rise in repeats.
float lineCover(float x, float wide, float rise) {
  return pulseCover(x, min(wide * rise, MAX_LINE_SHARE), rise);
}
vec3 analysisColor(vec3 world, vec3 n) {
  vec3 point = vWorld + uBack * towardsViewer(world, vSag, vBarycentric);
  float height = dot(point, uAxis) - uOffset;
  // How the height changes by a pixel to the right and upwards on the surface, both in the plane of the screen.
  vec3 axis = uViewRotation * uAxis;
  float rise = uPixel * length(axis.xy - axis.z * n.xy / max(abs(n.z), MIN_FACING) * sign(n.z));
  float x = height / uDistance;
  float dx = rise / uDistance;
  vec3 base;
  if (uBanded) {
    // A plane at the height of a line belongs to the band above it: its height is off by less than the least rise.
    float band = averageFloor(x + uLeastRise / uDistance, dx) + 0.5;
    base = bandColor((band * uDistance - uHeights.x) / max(uHeights.y - uHeights.x, MIN_SPAN));
  } else {
    base = encodeSrgb(lookTexel(vLook, 0).rgb);
  }
  float line = lineCover(x, uLineWidth, dx);
  if (uStrongEvery > 0.0) {
    line = max(line, lineCover(x / uStrongEvery, STRONG_WIDTH * uLineWidth, dx / uStrongEvery));
  }
  line *= smoothstep(uLeastRise, 2.0 * uLeastRise, rise);
  vec3 ink = uInkChosen ? uInk : (dot(decodeSrgb(base), LUMINANCE) >= INK_LUMINANCE ? DARK_INK : LIGHT_INK);
  return mix(base * formShade(n, CONTOUR_LEAST_SHADE), ink, line);
}
`;
