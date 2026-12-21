// GLSL of the face analyses: zebra stripes (reflected or isophotes), draft analysis, curvature maps and the strain tint, each a variant
// of one fragment shader compiled when the analysis is first shown. The faces are coloured flatly by the analysis and
// shaded a little by the view, so that the shape stays readable; the section cuts and caps them as it does the shading.
import { EMPHASIS_LEVELS } from '../../emphasis';
import { CURVATURE_FLAT_LIMIT, CURVATURE_QUANTITIES } from '../curvature';
import { STRAIN_LEAST_LARGEST, STRAIN_QUANTITIES } from '../strain';
import {
  CURVATURE_FLAT,
  CURVATURE_NONE,
  CURVATURE_RAMP,
  STRAIN_LARGEST,
  STRAIN_NONE,
  ZEBRA_DARK,
  ZEBRA_LIGHT,
} from '../palette';
import { HEADER, SECTION, SECTION_CAP } from './common';
import { FACE_OVERLAP, SURFACE_DEPTH } from './overlap';
import { faceVertex, QUADRATIC_NORMAL, SURFACE_INPUTS } from './surface';

/** The kinds of face analyses, each a variant of the shader. */
export type AnalysisKind = 'zebra' | 'draft' | 'curvature' | 'strain';

/** Whether an analysis colours by values per corner (the curvature map and the strain tint). */
export function hasCornerValues(kind: AnalysisKind): boolean {
  return kind === 'curvature' || kind === 'strain';
}

/** A colour as a GLSL constant. */
function glslColor([r, g, b]: readonly [number, number, number]): string {
  return `vec3(${r.toFixed(4)}, ${g.toFixed(4)}, ${b.toFixed(4)})`;
}

/** The vertex shader of an analysis: that of the faces, with the values of the corners where it has them. */
export function analysisVertex(kind: AnalysisKind): string {
  return faceVertex(hasCornerValues(kind));
}

/** The colouring of zebra stripes for the normal in world and in view coordinates. */
const ZEBRA = `
// Isophotes (fixed to the model, against the light uLight in world coordinates) or the reflection of stripes fixed to
// the view; the stripes over half a turn of the normal, the dark share of a stripe, turned a quarter.
uniform bool uIsophote;
uniform vec3 uLight;
uniform float uStripes;
uniform float uDarkShare;
uniform bool uTurned;
const float PI = 3.14159265359;
// The edges of a stripe are softened over this share of a stripe, less for very narrow stripes or gaps.
const float STRIPE_EDGE = 0.04;
const float STRIPE_EDGE_SHARE = 0.25;
const vec3 STRIPE_DARK = ${glslColor(ZEBRA_DARK)};
const vec3 STRIPE_LIGHT = ${glslColor(ZEBRA_LIGHT)};
vec3 analysisColor(vec3 world, vec3 n) {
  float angle;
  if (uIsophote) {
    angle = acos(clamp(dot(world, uLight), -1.0, 1.0));
  } else {
    vec3 r = reflect(vec3(0.0, 0.0, -1.0), n);
    float along = uTurned ? r.x : r.y;
    float across = uTurned ? r.y : r.x;
    angle = atan(along, length(vec2(across, r.z)));
  }
  float t = fract(angle * uStripes / PI);
  float w = uDarkShare;
  float e = min(STRIPE_EDGE, STRIPE_EDGE_SHARE * min(w, 1.0 - w));
  float light = smoothstep(w - e, w + e, t) * (1.0 - smoothstep(1.0 - e, 1.0 + e, t)) + (1.0 - smoothstep(-e, e, t));
  return mix(STRIPE_DARK, STRIPE_LIGHT, clamp(light, 0.0, 1.0));
}
`;

/** The colouring of a draft analysis for the face's own normal in world and the shaded normal in view coordinates. */
const DRAFT = `
// The pull direction (unit), the sine of the least draft angle, and the colours of the three classes.
uniform vec3 uPull;
uniform float uDraftSine;
uniform vec3 uPositive;
uniform vec3 uNegative;
uniform vec3 uNeeded;
// A face drafted by just the angle counts as drafted: its normals come from a mesh and lie a hair off the surface's.
const float MESH_NORMAL_SLACK = 2e-4;
// The shading by the view: the share of the colour seen edge on, the rest growing towards facing the viewer.
const float SHADE_EDGE_ON = 0.62;
const float SHADE_FACING = 0.38;
vec3 analysisColor(vec3 world, vec3 n) {
  float s = dot(world, uPull);
  float limit = uDraftSine - MESH_NORMAL_SLACK;
  vec3 c = s >= limit ? uPositive : (s <= -limit ? uNegative : uNeeded);
  return c * (SHADE_EDGE_ON + SHADE_FACING * abs(n.z));
}
`;

/** The colours of the ramp of a curvature map as GLSL constants. */
const RAMP_STOPS = CURVATURE_RAMP.length;

/** The colouring of a curvature map for the values of the corner and the shaded normal in view coordinates. */
const CURVATURE = `
in vec3 vValues;
// The quantity (see the numbers below), the range of the ramp and the number of its bands (0: continuous).
uniform int uQuantity;
uniform vec2 uRange;
uniform float uBands;
const int QUANTITY_GAUSSIAN = ${CURVATURE_QUANTITIES.gaussian};
const int QUANTITY_MEAN = ${CURVATURE_QUANTITIES.mean};
const int QUANTITY_MAX = ${CURVATURE_QUANTITIES.max};
const int QUANTITY_MIN = ${CURVATURE_QUANTITIES.min};
const int QUANTITY_RADIUS = ${CURVATURE_QUANTITIES.radius};
const int RAMP_STOPS = ${RAMP_STOPS};
const vec3 RAMP[RAMP_STOPS] = vec3[RAMP_STOPS](${CURVATURE_RAMP.map(glslColor).join(', ')});
const vec3 FLAT = ${glslColor(CURVATURE_FLAT)};
const vec3 NONE = ${glslColor(CURVATURE_NONE)};
// Below this curvature (1/mm) a region is flat and has no radius.
const float FLAT_LIMIT = ${CURVATURE_FLAT_LIMIT.toExponential()};
// The least span of a range, against a division by zero.
const float MIN_SPAN = 1e-30;
// The shading by the view: the share of the colour seen edge on, the rest growing towards facing the viewer; flat
// white is shaded less, so that it stays white.
const float SHADE_EDGE_ON = 0.66;
const float SHADE_FACING = 0.34;
const float FLAT_SHADE_EDGE_ON = 0.9;
const float FLAT_SHADE_FACING = 0.1;
vec3 ramp(float t) {
  float s = clamp(t, 0.0, 1.0) * float(RAMP_STOPS - 1);
  int i = min(int(s), RAMP_STOPS - 2);
  return mix(RAMP[i], RAMP[i + 1], s - float(i));
}
// The position on the ramp: see curvaturePosition, which this mirrors; -1 for a flat region of the radius.
float rampPosition(float k1, float k2) {
  float lo = uRange.x, hi = uRange.y;
  float t;
  if (uQuantity == QUANTITY_RADIUS) {
    float k = max(abs(k1), abs(k2));
    if (k < FLAT_LIMIT) return -1.0;
    t = 1.0 - (1.0 / k - lo) / max(hi - lo, MIN_SPAN);
  } else {
    float v = uQuantity == QUANTITY_GAUSSIAN ? k1 * k2
      : uQuantity == QUANTITY_MEAN ? 0.5 * (k1 + k2)
      : uQuantity == QUANTITY_MAX ? k1
      : k2;
    if (lo < 0.0 && hi > 0.0) t = v < 0.0 ? 0.5 - 0.5 * v / lo : 0.5 + 0.5 * v / hi;
    else t = (v - lo) / max(hi - lo, MIN_SPAN);
  }
  t = clamp(t, 0.0, 1.0);
  if (uBands > 0.5) t = (min(uBands - 1.0, floor(t * uBands)) + 0.5) / uBands;
  return t;
}
vec3 analysisColor(vec3 world, vec3 n) {
  if (vValues.z < 0.5) return NONE * (SHADE_EDGE_ON + SHADE_FACING * abs(n.z));
  float t = rampPosition(vValues.x, vValues.y);
  if (t < 0.0) return FLAT * (FLAT_SHADE_EDGE_ON + FLAT_SHADE_FACING * abs(n.z));
  return ramp(t) * (SHADE_EDGE_ON + SHADE_FACING * abs(n.z));
}
`;

/** The colouring of the strain tint for the values of the corner (length, angle) and the shaded normal in view space. */
const STRAIN = `
in vec3 vValues;
// The quantity (see the numbers below) and the change that shows fully.
uniform int uQuantity;
uniform float uLargest;
const int QUANTITY_LENGTH = ${STRAIN_QUANTITIES.length};
const int QUANTITY_ANGLE = ${STRAIN_QUANTITIES.angle};
const vec3 UNTINTED = ${glslColor(STRAIN_NONE)};
const vec3 LARGEST = ${glslColor(STRAIN_LARGEST)};
// The least span the change is divided by: see strainPosition, which this mirrors.
const float LEAST_LARGEST = ${STRAIN_LEAST_LARGEST.toExponential()};
// The shading by the view: the share of the colour seen edge on, the rest growing towards facing the viewer.
const float SHADE_EDGE_ON = 0.66;
const float SHADE_FACING = 0.34;
vec3 analysisColor(vec3 world, vec3 n) {
  float shade = SHADE_EDGE_ON + SHADE_FACING * abs(n.z);
  if (vValues.z < 0.5) return UNTINTED * shade;
  float change = uQuantity == QUANTITY_ANGLE ? vValues.y : vValues.x;
  float t = min(1.0, abs(change) / max(uLargest, LEAST_LARGEST));
  return mix(UNTINTED, LARGEST, t) * shade;
}
`;

/** The colouring of each kind. */
const COLORING: Readonly<Record<AnalysisKind, string>> = {
  zebra: ZEBRA,
  draft: DRAFT,
  curvature: CURVATURE,
  strain: STRAIN,
};

/**
 * The fragment shader of an analysis: the colour of `analysisColor` for the quadratic normal (flipped on back faces,
 * but for draft, which judges the face's own normal), the tint of emphasis, at the opacity `uOpacity`. Faces of
 * different bodies that lie on each other are shown in stripes of both (see `FACE_OVERLAP`).
 */
export function analysisFragment(kind: AnalysisKind): string {
  return `${HEADER}
${QUADRATIC_NORMAL}
${SURFACE_INPUTS}
${SECTION}
${SECTION_CAP}
${SURFACE_DEPTH}
${FACE_OVERLAP}
${COLORING[kind]}
const int EMPHASIS_LEVELS = ${EMPHASIS_LEVELS};
uniform vec3 uTint[EMPHASIS_LEVELS];
uniform float uTintWeight;
uniform mat3 uViewRotation;
uniform float uOpacity;
out vec4 outColor;
void main() {
  if (cutAway(vWorld) || hiddenInterior(vFlags)) discard;
  if (isCap(vFlags)) {
    outColor = vec4(uCapColor, uOpacity);
    return;
  }
  vec3 world = normalize(quadraticNormal(vNormal, vSide0, vSide1, vSide2, vBarycentric));
  // Hidden fragments are discarded at the end, after everything that takes derivatives.
  float shown = overlapShare(surfaceDepth(vWorld, world, vSag, vBarycentric), bodyNumber(vFlags));
  vec3 n = normalize(uViewRotation * world);
  if (!gl_FrontFacing) n = -n;
  ${kind === 'draft' ? '' : 'if (!gl_FrontFacing) world = -world;'}
  vec3 color = analysisColor(world, n) * shown;
  if (shown == 0.0) discard;
  int e = int(vEmphasis);
  outColor = vec4(mix(color, uTint[e], e == 0 ? 0.0 : uTintWeight), uOpacity);
}
`;
}
