// GLSL of lines: every line of the view (edges, borders of base planes, debug values, sketch curves, the marks of
// analyses) as screen space quads, one per segment, coloured and sized by the object's emphasis and antialiased by
// their coverage of each pixel, as a 2D canvas strokes a path with round caps and joins, solid or dashed.
import { EMPHASIS_LEVELS, EMPHASIS_NONE } from '../../emphasis';
import { SLOT_FLAG_EMPHASIZED_ONLY } from '../../scene/view-geometry';
import {
  ATTRIBUTE_SEGMENT_COLOR,
  ATTRIBUTE_SEGMENT_END,
  ATTRIBUTE_SEGMENT_WIDTH,
  ATTRIBUTES,
  HEADER,
  PLACED_STATE,
  PLACEMENT,
  SECTION,
  SLOT_STATE,
} from './common';

/**
 * How far a segment's quad reaches beyond the line's half width, in device pixels: the coverage falls off over the
 * half pixel outside the half width, and one pixel leaves room for it at every angle of the segment.
 */
export const LINE_FRINGE_PIXELS = 1;

/**
 * The narrowest line drawn, in device pixels. A thinner one (e.g. at a pixel ratio below 1) is drawn this wide and
 * fainter in proportion, so that it neither breaks up between pixels nor flickers as it moves.
 */
export const LINE_MIN_WIDTH_PIXELS = 1;

/**
 * The depth of the layers of lines drawn over everything, per emphasis code (see `uLayered`): the depth range shared by
 * the codes, so that all of them lie in front of the cleared depth.
 */
export const LINE_LAYER_DEPTH = 1 / EMPHASIS_LEVELS;

/**
 * The vertex shader of lines: places the corner of the quad around the segment from `aPosition` to `aSegmentEnd` that
 * the low two bits of `gl_VertexID` name (bit 0: at the end, bit 1: on the left side; see `SEGMENT_QUAD_CORNERS`), in
 * device pixels, and hands the fragment shader its position relative to the segment.
 *
 * The depth is the segment's own, pulled towards the viewer by `uPull` (a share of the depth range), so that lines on
 * faces are drawn over them; with `uLayered` it is instead the emphasis code, for lines over everything, emphasized
 * ones on top. The camera is orthographic: `w` is 1, and the depth along the segment is linear on the screen. A segment
 * of a slot drawn only while emphasized (see `SLOT_FLAG_EMPHASIZED_ONLY`) without emphasis collapses to a point outside
 * the clip volume and draws nothing.
 *
 * With `ownStyle` a segment without emphasis takes its colour (`aColor`, with alpha) and width (`aWidth`) from its
 * record instead of the tables of the emphasis, and is not drawn at all where its alpha is zero; `uStyleScale` (a
 * factor on the alpha and one on the width, for every segment) draws the lines fainter and thinner where they lie
 * behind the faces.
 */
export function lineVertex(ownStyle: boolean): string {
  const attributes = ownStyle
    ? `layout(location = ${ATTRIBUTE_SEGMENT_COLOR}) in vec4 aColor;
layout(location = ${ATTRIBUTE_SEGMENT_WIDTH}) in float aWidth;`
    : '';
  const style = ownStyle
    ? `bool own = code == EMPHASIS_NONE;
  if (own && aColor.a <= 0.0) {
    gl_Position = CLIPPED;
    return;
  }
  float width = (own ? aWidth : uWidths[code]) * uStyleScale.y * uPixelRatio;
  vColor = own ? aColor : uColors[code];
  vColor.a *= uStyleScale.x;`
    : `float width = uWidths[code] * uPixelRatio;
  vColor = uColors[code];`;
  return `${HEADER}
${ATTRIBUTES}
layout(location = ${ATTRIBUTE_SEGMENT_END}) in vec3 aSegmentEnd;
${attributes}
${SLOT_STATE}
${PLACEMENT}
${PLACED_STATE}
const int EMPHASIS_LEVELS = ${EMPHASIS_LEVELS};
const float FRINGE = float(${LINE_FRINGE_PIXELS});
const float MIN_WIDTH = float(${LINE_MIN_WIDTH_PIXELS});
const float LAYER_DEPTH = ${LINE_LAYER_DEPTH};
const int EMPHASIS_NONE = ${EMPHASIS_NONE};
const uint SLOT_FLAG_EMPHASIZED_ONLY = ${SLOT_FLAG_EMPHASIZED_ONLY}u;
// A point beyond the far plane: a quad whose corners all lie there is clipped away.
const vec4 CLIPPED = vec4(0.0, 0.0, 2.0, 1.0);
uniform mat4 uViewProjection;
uniform vec4 uColors[EMPHASIS_LEVELS];
// Widths in CSS pixels by emphasis.
uniform float uWidths[EMPHASIS_LEVELS];
uniform float uPixelRatio;
// The drawing buffer in device pixels.
uniform vec2 uViewport;
uniform float uPull;
uniform bool uLayered;
// A factor on the alpha and one on the width of every segment; used with segments of their own style.
uniform vec2 uStyleScale;
// Position in device pixels: x along the segment from its start, y across it; and in the world, along the segment.
out vec2 vLocal;
out vec3 vWorld;
flat out float vLength;
flat out float vHalfWidth;
flat out vec4 vColor;
void main() {
  uvec4 state = placedState(aSlot);
  int code = int(state.x);
  if (code == EMPHASIS_NONE && (state.w & SLOT_FLAG_EMPHASIZED_ONLY) != 0u) {
    gl_Position = CLIPPED;
    return;
  }
  ${style}
  vColor.a *= min(width / MIN_WIDTH, 1.0);
  vHalfWidth = 0.5 * max(width, MIN_WIDTH);
  vec3 from = placed(aPosition);
  vec3 to = placed(aSegmentEnd);
  vec4 start = uViewProjection * vec4(from, 1.0);
  vec4 end = uViewProjection * vec4(to, 1.0);
  vec2 toPixels = 0.5 * uViewport;
  vec2 a = start.xy * toPixels;
  vec2 d = end.xy * toPixels - a;
  vLength = length(d);
  // A segment seen end on has no direction on the screen; its quad is then a square around its point.
  vec2 along = vLength > 0.0 ? d / vLength : vec2(1.0, 0.0);
  vec2 across = vec2(-along.y, along.x);
  float reach = vHalfWidth + FRINGE;
  float atEnd = float(gl_VertexID & 1);
  float side = (gl_VertexID & 2) == 0 ? -1.0 : 1.0;
  vLocal = vec2(mix(-reach, vLength + reach, atEnd), side * reach);
  vec2 screen = a + along * vLocal.x + across * vLocal.y;
  // The world point beside which the corner lies: on the segment's line, beyond its ends by the reach on the screen.
  vWorld = vLength > 0.0 ? mix(from, to, vLocal.x / vLength) : from;
  float depth = uLayered ? -float(code) * LAYER_DEPTH : mix(start.z, end.z, atEnd) - uPull;
  gl_Position = vec4(screen / toPixels, depth, 1.0);
}
`;
}

/** The vertex shader of the lines of the model: see `lineVertex`. */
export const LINE_VERTEX = lineVertex(false);

/** The vertex shader of lines that carry their own style (the lines of a cage): see `lineVertex`. */
export const STYLED_LINE_VERTEX = lineVertex(true);

/**
 * The fragment shader of lines: the share of the pixel the line covers, from its distance to the segment (a capsule
 * of the half width, which gives round caps and, where segments meet, round joins), with a falloff one pixel wide.
 * With `uDash` (the length of a dash and of a gap, in device pixels) the gaps along each segment are left out.
 */
export const LINE_FRAGMENT = `${HEADER}
${SECTION}
in vec2 vLocal;
in vec3 vWorld;
flat in float vLength;
flat in float vHalfWidth;
flat in vec4 vColor;
uniform vec2 uDash;
out vec4 outColor;
void main() {
  if (cutAway(vWorld)) discard;
  if (uDash.x > 0.0 && mod(max(vLocal.x, 0.0), uDash.x + uDash.y) > uDash.x) discard;
  float beyond = max(max(-vLocal.x, vLocal.x - vLength), 0.0);
  float distance = length(vec2(beyond, vLocal.y));
  float coverage = clamp(vHalfWidth + 0.5 - distance, 0.0, 1.0);
  if (coverage <= 0.0) discard;
  outColor = vec4(vColor.rgb, vColor.a * coverage);
}
`;
