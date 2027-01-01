// GLSL of the face analyses: zebra stripes (reflected or isophotes), contour lines, the sides of the faces, draft
// analysis, curvature maps and the strain tint, each a variant of one fragment shader compiled when the analysis is
// first shown. The faces are coloured flatly by the analysis and shaded a little by the view, so that the shape stays
// readable; the section cuts and caps them as it does the shading.
import type { FaceAnalysis } from '../../api';
import { EMPHASIS_LEVELS } from '../../emphasis';
import { CURVATURE_FLAT_LIMIT, CURVATURE_QUANTITIES } from '../curvature';
import { STRAIN_LEAST_LARGEST, STRAIN_QUANTITIES } from '../strain';
import {
  CURVATURE_FLAT,
  CURVATURE_NONE,
  CURVATURE_RAMP,
  SIDE_BACK,
  SIDE_FRONT,
  STRAIN_LARGEST,
  STRAIN_NONE,
  ZEBRA_DARK,
  ZEBRA_LIGHT,
} from '../palette';
import { glslColor, glslRamp, HEADER, SECTION, SECTION_CAP, TABLE_TEXEL } from './common';
import { CONTOURS } from './contours';
import { FORM_SHADE } from './form';
import { FACE_OVERLAP, SURFACE_DEPTH } from './overlap';
import { PATTERN_COVER } from './stripes';
import { faceVertex, QUADRATIC_NORMAL, SURFACE_INPUTS, type VertexValues } from './surface';

/** The kinds of face analyses, each a variant of the shader. */
export type AnalysisKind = FaceAnalysis['kind'];

/**
 * Where an analysis has the values it colours by: at the corners of the triangles (the strain tint), over them (the
 * normals of zebra stripes and draft, the curvatures of a curvature map), or none, as contour lines and the sides of
 * the faces, which follow from the mesh.
 */
export function analysisValues(kind: AnalysisKind): VertexValues {
  switch (kind) {
    case 'strain':
      return 'corners';
    case 'zebra':
    case 'draft':
    case 'field':
    case 'curvature':
      return 'lattice';
    case 'contours':
    case 'sides':
      return 'none';
  }
}

/** Whether an analysis colours by values only the faces of a model have: the others show any face by its normals. */
export function needsValues(kind: AnalysisKind): boolean {
  return kind === 'field' || kind === 'curvature' || kind === 'strain';
}

/**
 * The value of an analysis at a pixel between the nodes of its triangle (see `FaceValues`, `layOutLattices`):
 * `hasLattice` tells whether the triangle has values, `latticeValue` gives the numbers at the place of the pixel.
 *
 * That place is one the triangle covers. A pixel at a side of the triangle may have its middle beyond it, and the weights
 * of the corners there are no place of the triangle; brought back into it they are one far along the side where the
 * triangle is narrow.
 */
export const LATTICE_VALUE = `
flat in uvec2 vLattice;
centroid in vec3 vPlace;
uniform sampler2D uLatticeNodes;
bool hasLattice() {
  return vLattice.x != 0u;
}
// The node a steps towards corner 1 and b towards corner 2, of 2m steps along each side.
vec3 latticeNode(int m, ivec2 ab) {
  int node = ab.y * (2 * m + 1) - ab.y * (ab.y - 1) / 2 + ab.x;
  return tableTexel(uLatticeNodes, int(vLattice.x) - 1 + node).xyz;
}
vec3 latticeValue() {
  int m = int(vLattice.y);
  if (m == 0) return latticeNode(0, ivec2(0));
  // The place lies in the triangle but for the rounding.
  vec3 inside = max(vPlace, 0.0);
  vec2 at = inside.yz / (inside.x + inside.y + inside.z) * float(m);
  // The small triangle: the lower half of the cell, or the upper one, which is the lower one turned by half a turn.
  int column = min(int(at.x), m - 1);
  int row = min(int(at.y), m - 1 - column);
  vec2 w = at - vec2(column, row);
  bool turned = w.x + w.y > 1.0 && column + row + 2 <= m;
  if (turned) w = 1.0 - w;
  float w0 = 1.0 - w.x - w.y;
  ivec2 corner = 2 * ivec2(column, row) + (turned ? 2 : 0);
  int s = turned ? -1 : 1;
  return latticeNode(m, corner) * (w0 * (2.0 * w0 - 1.0))
    + latticeNode(m, corner + ivec2(2 * s, 0)) * (w.x * (2.0 * w.x - 1.0))
    + latticeNode(m, corner + ivec2(0, 2 * s)) * (w.y * (2.0 * w.y - 1.0))
    + latticeNode(m, corner + ivec2(s, 0)) * (4.0 * w0 * w.x)
    + latticeNode(m, corner + ivec2(s, s)) * (4.0 * w.x * w.y)
    + latticeNode(m, corner + ivec2(0, s)) * (4.0 * w.y * w0);
}
`;

/** The vertex shader of an analysis: that of the faces, with its values. */
export function analysisVertex(kind: AnalysisKind): string {
  return faceVertex(analysisValues(kind));
}

/** The colouring of zebra stripes for the normal in world and in view coordinates. */
const ZEBRA = `
${PATTERN_COVER}
${FORM_SHADE}
// The unit axis of the stripes in world coordinates: a stripe holds the directions of about the same angle to it. The
// direction is that in which the viewer sees the room mirrored in the face, or the face's normal.
uniform vec3 uStripeAxis;
uniform bool uMirrored;
// The stripes over half a turn of the direction, and the dark share of a stripe.
uniform float uStripes;
uniform float uDarkShare;
const float PI = 3.14159265359;
const vec3 STRIPE_DARK = ${glslColor(ZEBRA_DARK)};
const vec3 STRIPE_LIGHT = ${glslColor(ZEBRA_LIGHT)};
// The share of the colour that shows where the face turns away from the light: a hint of the form, no more, so that
// the stripes keep their contrast.
const float ZEBRA_LEAST_SHADE = 0.78;
vec3 analysisColor(vec3 world, vec3 n) {
  vec3 seen = uMirrored ? reflect(-uBack, world) : world;
  // The angle above the plane across the axis; the arctangent keeps its digits near the axis, where the cosine is flat.
  float angle = atan(dot(seen, uStripeAxis), length(cross(seen, uStripeAxis)));
  float x = angle * uStripes / PI;
  // The change over a pixel is taken from the angle, which has no jump, not from the place within a stripe.
  float light = pulseCover(x, 1.0 - uDarkShare, length(vec2(dFdx(x), dFdy(x))));
  return mix(STRIPE_DARK, STRIPE_LIGHT, light) * formShade(n, ZEBRA_LEAST_SHADE);
}
`;

/** The colouring of the sides of the faces. */
const SIDES = `
${FORM_SHADE}
const vec3 FRONT_SIDE = ${glslColor(SIDE_FRONT)};
const vec3 BACK_SIDE = ${glslColor(SIDE_BACK)};
// The share of the colour that shows where the face turns away from the light: enough shade to read the form, and
// little enough for a shaded front to stay lighter than any back.
const float SIDES_LEAST_SHADE = 0.68;
vec3 analysisColor(vec3 world, vec3 n) {
  return (gl_FrontFacing ? FRONT_SIDE : BACK_SIDE) * formShade(n, SIDES_LEAST_SHADE);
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
// A face drafted by just the angle counts as drafted: the normals shown lie a hair off the surface's.
const float NORMAL_SLACK = 3e-4;
// The shading by the view: the share of the colour seen edge on, the rest growing towards facing the viewer.
const float SHADE_EDGE_ON = 0.62;
const float SHADE_FACING = 0.38;
vec3 analysisColor(vec3 world, vec3 n) {
  float s = dot(world, uPull);
  float limit = uDraftSine - NORMAL_SLACK;
  vec3 c = s >= limit ? uPositive : (s <= -limit ? uNegative : uNeeded);
  return c * (SHADE_EDGE_ON + SHADE_FACING * abs(n.z));
}
`;

/** The colouring of a curvature map for the principal curvatures at the pixel and the shaded normal in view coordinates. */
const CURVATURE = `
// The quantity (see the numbers below), the range of the ramp and the number of its bands (0: continuous).
uniform int uQuantity;
uniform vec2 uRange;
uniform float uBands;
const int QUANTITY_GAUSSIAN = ${CURVATURE_QUANTITIES.gaussian};
const int QUANTITY_MEAN = ${CURVATURE_QUANTITIES.mean};
const int QUANTITY_MAX = ${CURVATURE_QUANTITIES.max};
const int QUANTITY_MIN = ${CURVATURE_QUANTITIES.min};
const int QUANTITY_RADIUS = ${CURVATURE_QUANTITIES.radius};
${glslRamp('ramp', CURVATURE_RAMP)}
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
  if (!hasLattice()) return NONE * (SHADE_EDGE_ON + SHADE_FACING * abs(n.z));
  vec2 k = latticeValue().xy;
  float t = rampPosition(k.x, k.y);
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

/**
 * The normal in world coordinates each kind colours by: for stripes and draft that of the surface where the face has it
 * over its triangles, the quadratic normal of the mesh else.
 */
const SURFACE_NORMAL = 'hasLattice() ? normalize(latticeValue()) : mesh';
const SEEN_NORMAL: Readonly<Record<AnalysisKind, string>> = {
  zebra: SURFACE_NORMAL,
  draft: SURFACE_NORMAL,
  curvature: 'mesh',
  field: 'mesh',
  strain: 'mesh',
  contours: 'mesh',
  sides: 'mesh',
};

/** The colouring of each kind. */
const COLORING: Readonly<Record<AnalysisKind, string>> = {
  zebra: ZEBRA,
  contours: CONTOURS,
  sides: SIDES,
  draft: DRAFT,
  curvature: CURVATURE,
  field: CURVATURE,
  strain: STRAIN,
};

/** Whether an analysis reads the face's own normal, out of its front, instead of the one turned to the viewer. */
function readsOwnNormal(kind: AnalysisKind): boolean {
  return kind === 'draft' || kind === 'contours';
}

/**
 * The fragment shader of an analysis: the colour of `analysisColor` for the normal of `SEEN_NORMAL` (flipped on back
 * faces, but for the analyses that read the face's own), the tint of emphasis, at the opacity `uOpacity`. Faces of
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
${analysisValues(kind) === 'lattice' ? TABLE_TEXEL + LATTICE_VALUE : ''}
uniform mat3 uViewRotation;
${COLORING[kind]}
const int EMPHASIS_LEVELS = ${EMPHASIS_LEVELS};
uniform vec3 uTint[EMPHASIS_LEVELS];
uniform float uTintWeight;
uniform float uOpacity;
out vec4 outColor;
void main() {
  vec3 mesh = normalize(quadraticNormal(vNormal, vSide0, vSide1, vSide2, vBarycentric));
  float shown = overlapShare(surfaceDepth(vWorld, mesh, vSag, vBarycentric), bodyNumber(vFlags));
  vec3 world = ${SEEN_NORMAL[kind]};
  vec3 n = normalize(uViewRotation * world);
  if (!gl_FrontFacing) n = -n;
  ${readsOwnNormal(kind) ? '' : 'if (!gl_FrontFacing) world = -world;'}
  vec3 color = analysisColor(world, n) * shown;
  // Fragments are discarded after everything that takes derivatives, which are undefined next to a discarded one.
  if (cutAway(vWorld) || hiddenInterior(vFlags)) discard;
  if (isCap(vFlags)) {
    outColor = vec4(uCapColor, uOpacity);
    return;
  }
  if (shown == 0.0) discard;
  int e = int(vEmphasis);
  outColor = vec4(mix(color, uTint[e], e == 0 ? 0.0 : uTintWeight), uOpacity);
}
`;
}
