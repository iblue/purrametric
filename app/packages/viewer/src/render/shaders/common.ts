// GLSL shared by the shaders: the version header, the fixed attribute locations, the microfacet model, sampling of the
// hemisphere, the slot states, the tables of float records, the relief of cosmetic threads, the section and its caps,
// tone mapping and the sRGB encoding of the output.
import type { Vec3 } from '../../api';
import { SLOT_BODY_SHIFT, SLOT_FLAG_SHEET } from '../../scene/view-geometry';
import { LUMINANCE_WEIGHTS } from '../materials';

/** The attribute locations, fixed in every vertex shader, so that one vertex array serves all programs. */
export const ATTRIBUTE_POSITION = 0;
export const ATTRIBUTE_NORMAL = 1;
export const ATTRIBUTE_SIDE_0 = 2;
export const ATTRIBUTE_SIDE_1 = 3;
export const ATTRIBUTE_SIDE_2 = 4;
export const ATTRIBUTE_SLOT = 5;
/** The end of a line segment; its start is at `ATTRIBUTE_POSITION`. */
export const ATTRIBUTE_SEGMENT_END = 6;
/** The values of a face analysis at a corner (see `CornerValueBuffer`). */
export const ATTRIBUTE_VALUES = 7;
/** The colour of a line segment of its own, with alpha (see `SegmentBuffer`, layout `styled`). */
export const ATTRIBUTE_SEGMENT_COLOR = 8;
/** The width of a line segment of its own, in CSS pixels. */
export const ATTRIBUTE_SEGMENT_WIDTH = 9;
/** The rows of the matrix of an instance's pose (see `INSTANCE_ROWS`). */
export const ATTRIBUTE_PLACEMENT_0 = 10;
export const ATTRIBUTE_PLACEMENT_1 = 11;
export const ATTRIBUTE_PLACEMENT_2 = 12;
/** The state of an instance (see `INSTANCE_STATE`). */
export const ATTRIBUTE_INSTANCE = 13;

/**
 * The width of the textures that hold the slot states, in texels; a view with more slots uses more rows. WebGL2
 * guarantees textures twice as wide.
 */
export const SLOT_TEXTURE_WIDTH = 1024;

/**
 * The steps of the depth buffers (24 bits), in which the constant units of a polygon offset and the slack between two
 * depths count.
 */
export const DEPTH_STEPS = 2 ** 24;

/** The header of every shader: GLSL ES 3.00 with high precision, which the depth and normal computations need. */
export const HEADER = `#version 300 es
precision highp float;
precision highp int;
precision highp usampler2D;
precision highp sampler2D;
precision highp sampler2DShadow;
`;

/** A colour as a GLSL constant. */
export function glslColor([r, g, b]: Vec3): string {
  return `vec3(${r.toFixed(4)}, ${g.toFixed(4)}, ${b.toFixed(4)})`;
}

/**
 * A GLSL function `name(t)` that gives the colour at `t` on a ramp of colours in equal steps, from the first at 0 to
 * the last at 1, those beyond it at its ends.
 *
 * # Preconditions
 * The ramp has at least two colours.
 */
export function glslRamp(name: string, colors: readonly Vec3[]): string {
  return `vec3 ${name}(float t) {
  const vec3 STOPS[${colors.length}] = vec3[${colors.length}](${colors.map(glslColor).join(', ')});
  float s = clamp(t, 0.0, 1.0) * ${(colors.length - 1).toFixed(1)};
  int i = min(int(s), ${colors.length - 2});
  return mix(STOPS[i], STOPS[i + 1], s - float(i));
}`;
}

/** The light by which the simple shadings show form, in view coordinates (any length): upper left in front. */
export const VIEW_LIGHT = `
const vec3 VIEW_LIGHT = vec3(-0.35, 0.55, 0.75);
`;

/** The weights of the linear components in the luminance of a colour (ITU-R BT.709). */
export const LUMINANCE = `
const vec3 LUMINANCE = vec3(${LUMINANCE_WEIGHTS.join(', ')});
`;

/**
 * The attribute declarations of the vertex shaders, at their fixed locations. A side of a triangle is the correction
 * of its normal (xyz) and its sag (w), see `expandFaceCorners`.
 */
export const ATTRIBUTES = `
layout(location = ${ATTRIBUTE_POSITION}) in vec3 aPosition;
layout(location = ${ATTRIBUTE_NORMAL}) in vec3 aNormal;
layout(location = ${ATTRIBUTE_SIDE_0}) in vec4 aSide0;
layout(location = ${ATTRIBUTE_SIDE_1}) in vec4 aSide1;
layout(location = ${ATTRIBUTE_SIDE_2}) in vec4 aSide2;
layout(location = ${ATTRIBUTE_SLOT}) in float aSlot;
`;

/**
 * The state of an object by its slot: x the emphasis code, y the row of its look, z the number of the hole of its
 * cosmetic thread (0 for none; see `slotThread`), w its flags (see `SLOT_FLAG_SHEET`). Used in vertex shaders, so that
 * a triangle fetches it once per corner rather than once per pixel.
 */
export const SLOT_STATE = `
uniform usampler2D uSlotStates;
const int SLOT_TEXTURE_WIDTH = ${SLOT_TEXTURE_WIDTH};
uvec4 slotState(float slot) {
  int s = int(slot + 0.5);
  return texelFetch(uSlotStates, ivec2(s % SLOT_TEXTURE_WIDTH, s / SLOT_TEXTURE_WIDTH), 0);
}
// The number of the hole of a thread from a slot state: 0 for none, else its index in the thread table plus 1.
uint slotThread(uvec4 state) {
  return state.z;
}
`;

/**
 * The pose of the instance a vertex is drawn for (see `INSTANCE_FLOATS`), as the rows of its matrix: `placed` takes a
 * point into the world, `turned` a direction. A draw that is not instanced reads the identity (see `placeAtIdentity`).
 */
export const PLACEMENT = `
layout(location = ${ATTRIBUTE_PLACEMENT_0}) in vec4 aPlacement0;
layout(location = ${ATTRIBUTE_PLACEMENT_1}) in vec4 aPlacement1;
layout(location = ${ATTRIBUTE_PLACEMENT_2}) in vec4 aPlacement2;
vec3 placed(vec3 p) {
  vec4 h = vec4(p, 1.0);
  return vec3(dot(aPlacement0, h), dot(aPlacement1, h), dot(aPlacement2, h));
}
vec3 turned(vec3 v) {
  return vec3(dot(aPlacement0.xyz, v), dot(aPlacement1.xyz, v), dot(aPlacement2.xyz, v));
}
`;

/**
 * The state of a slot of the unit the instance a vertex is drawn for draws (see `INSTANCE_STATE`): its emphasis and
 * look those of the instance where it has them, its body the instance's. A draw that is not instanced reads a state
 * that keeps the slot's own (see `placeAtIdentity`).
 *
 * # Preconditions
 * The shader includes `SLOT_STATE` before.
 */
export const PLACED_STATE = `
layout(location = ${ATTRIBUTE_INSTANCE}) in vec4 aInstance;
const uint PLACED_BODY_SHIFT = ${SLOT_BODY_SHIFT}u;
uvec4 placedState(float slot) {
  uvec4 state = slotState(slot + aInstance.z);
  if (aInstance.x > 0.5) state.x = uint(aInstance.x + 0.5);
  if (aInstance.y > 0.5) state.y = uint(aInstance.y + 0.5) - 1u;
  if (aInstance.w > 0.5) {
    uint flags = state.w & ((1u << PLACED_BODY_SHIFT) - 1u);
    state.w = (uint(aInstance.w + 0.5) << PLACED_BODY_SHIFT) | flags;
  }
  return state;
}
`;

/**
 * The texel of a table of float records (see `FloatTableTexture`): the texels of all records follow each other in rows
 * as wide as those of the slot states.
 */
export const TABLE_TEXEL = `
const int TABLE_WIDTH = ${SLOT_TEXTURE_WIDTH};
vec4 tableTexel(sampler2D table, int texel) {
  return texelFetch(table, ivec2(texel % TABLE_WIDTH, texel / TABLE_WIDTH), 0);
}
`;

/** Texels per hole in the thread table (see `ViewGeometry.threadHoles`). */
export const THREAD_RECORD_TEXELS = 3;

/**
 * The relief of a cosmetic thread, drawn on the faces that carry it, not built: the normal is tilted along the axis by
 * a wave over the turns of a right-hand helix with the pitch of the thread, so that the light shows its flanks, and
 * the roots are darkened. The turns are counted along the axis from the start of the hole and around it from the
 * direction across the axis; a thread of a depth ends that far from the start. Where the turns come closer than a few
 * pixels the relief fades out, so that a fine thread far away does not flicker.
 *
 * # Preconditions
 * The shader includes `TABLE_TEXEL` before.
 */
export const THREAD_RELIEF = `
uniform sampler2D uThreads;
const int THREAD_RECORD_TEXELS = ${THREAD_RECORD_TEXELS};
const float TAU = 6.28318530718;
// How far the normal tilts along the axis at the steepest of a flank: about the 30 degrees of a metric flank.
const float THREAD_FLANK_TILT = 0.6;
// How much darker the root of a turn is than its crest, as if the light reached less far into it.
const float THREAD_ROOT_SHADE = 0.35;
// Between these turns per pixel the relief fades out: sharp below a quarter, gone at half, where it would alias.
const float THREAD_FADE_START = 0.25;
const float THREAD_FADE_END = 0.5;
vec4 threadTexel(int texel) {
  return tableTexel(uThreads, texel);
}
// The normal with the relief of the thread of the hole numbered hole at world, and the factor on the base colour;
// the normal unchanged and 1 for hole 0. Computed for every fragment alike, so that the derivatives are defined.
vec4 threadRelief(vec3 world, vec3 normal, uint hole) {
  bool threaded = hole != 0u;
  int texel = (threaded ? int(hole) - 1 : 0) * THREAD_RECORD_TEXELS;
  vec4 startPitch = threadTexel(texel);
  vec4 axisDepth = threadTexel(texel + 1);
  vec4 radialBounded = threadTexel(texel + 2);
  vec3 axis = axisDepth.xyz;
  float pitch = threaded ? startPitch.w : 1.0;
  vec3 q = world - startPitch.xyz;
  float along = dot(q, axis);
  float turns = along / pitch;
  vec3 across = q - axis * along;
  float angle = atan(dot(across, cross(axis, radialBounded.xyz)), dot(across, radialBounded.xyz));
  // Constant along a right-hand helix: a turn about the axis advances one pitch into the hole.
  float wave = TAU * turns - angle;
  float sharp = 1.0 - smoothstep(THREAD_FADE_START, THREAD_FADE_END, fwidth(turns));
  bool beyond = radialBounded.w > 0.5 && along > axisDepth.w;
  float strength = threaded && !beyond ? sharp : 0.0;
  vec3 tilted = normalize(normal + axis * (THREAD_FLANK_TILT * strength * sin(wave)));
  return vec4(tilted, 1.0 - THREAD_ROOT_SHADE * strength * (0.5 + 0.5 * cos(wave)));
}
`;

/**
 * The microfacet model (GGX distribution, height-correlated Smith visibility) and the sampling of the hemisphere for
 * the prefiltering of the studio light (Hammersley points, GGX importance samples).
 */
export const MICROFACET = `
const float PI = 3.14159265359;
// GGX normal distribution; a is the squared perceptual roughness.
float distributionGgx(float NoH, float a) {
  float a2 = a * a;
  float f = (NoH * a2 - NoH) * NoH + 1.0;
  return a2 / (PI * f * f);
}
// Height-correlated Smith visibility, the geometry term divided by 4 NoL NoV.
float visibilitySmith(float NoV, float NoL, float a) {
  float a2 = a * a;
  float gv = NoL * sqrt(NoV * NoV * (1.0 - a2) + a2);
  float gl = NoV * sqrt(NoL * NoL * (1.0 - a2) + a2);
  return 0.5 / (gv + gl);
}
// The point i of n of the Hammersley set: i / n and the radical inverse of i in base 2.
vec2 hammersley(uint i, uint n) {
  uint b = (i << 16u) | (i >> 16u);
  b = ((b & 0x55555555u) << 1u) | ((b & 0xAAAAAAAAu) >> 1u);
  b = ((b & 0x33333333u) << 2u) | ((b & 0xCCCCCCCCu) >> 2u);
  b = ((b & 0x0F0F0F0Fu) << 4u) | ((b & 0xF0F0F0F0u) >> 4u);
  b = ((b & 0x00FF00FFu) << 8u) | ((b & 0xFF00FF00u) >> 8u);
  const float TWO_TO_MINUS_32 = 2.3283064365386963e-10;
  return vec2(float(i) / float(n), float(b) * TWO_TO_MINUS_32);
}
// An orthonormal frame with n as its z axis.
mat3 frameAround(vec3 n) {
  // Away from the poles z is a good helper axis; near them x is.
  const float POLE_COSINE = 0.999;
  vec3 helper = abs(n.z) < POLE_COSINE ? vec3(0.0, 0.0, 1.0) : vec3(1.0, 0.0, 0.0);
  vec3 x = normalize(cross(helper, n));
  return mat3(x, cross(n, x), n);
}
// A half vector distributed by GGX around z for the point xi of the unit square.
vec3 sampleGgx(vec2 xi, float a) {
  float phi = 2.0 * PI * xi.x;
  float c = sqrt((1.0 - xi.y) / (1.0 + (a * a - 1.0) * xi.y));
  float s = sqrt(1.0 - c * c);
  return vec3(cos(phi) * s, sin(phi) * s, c);
}
`;

/**
 * Tone mapping and output: the Khronos PBR Neutral operator (base colours stay true up to its start of compression,
 * highlights roll off towards white) and the sRGB encoding.
 */
export const OUTPUT = `
// Khronos PBR Neutral: the start of compression, the strength of the desaturation of highlights, and the toe that
// removes a constant offset from dark colours.
const float NEUTRAL_START = 0.76;
const float NEUTRAL_DESATURATION = 0.15;
const float NEUTRAL_TOE_END = 0.08;
const float NEUTRAL_TOE_SCALE = 6.25;
const float NEUTRAL_OFFSET = 0.04;
vec3 toneMapNeutral(vec3 c) {
  float x = min(c.r, min(c.g, c.b));
  float offset = x < NEUTRAL_TOE_END ? x - NEUTRAL_TOE_SCALE * x * x : NEUTRAL_OFFSET;
  c -= offset;
  float peak = max(c.r, max(c.g, c.b));
  if (peak < NEUTRAL_START) return c;
  float d = 1.0 - NEUTRAL_START;
  float newPeak = 1.0 - d * d / (peak + d - NEUTRAL_START);
  c *= newPeak / peak;
  float g = 1.0 - 1.0 / (NEUTRAL_DESATURATION * (peak - newPeak) + 1.0);
  return mix(c, vec3(newPeak), g);
}
// The sRGB transfer function (IEC 61966-2-1).
const float SRGB_LINEAR_LIMIT = 0.0031308;
const float SRGB_LINEAR_SLOPE = 12.92;
const float SRGB_OFFSET = 0.055;
const float SRGB_GAMMA = 2.4;
vec3 encodeSrgb(vec3 c) {
  c = clamp(c, 0.0, 1.0);
  vec3 power = (1.0 + SRGB_OFFSET) * pow(c, vec3(1.0 / SRGB_GAMMA)) - SRGB_OFFSET;
  return mix(c * SRGB_LINEAR_SLOPE, power, step(SRGB_LINEAR_LIMIT, c));
}
// The inverse of encodeSrgb: below this encoded value the transfer function is linear.
const float SRGB_ENCODED_LIMIT = 0.04045;
vec3 decodeSrgb(vec3 c) {
  vec3 power = pow((c + SRGB_OFFSET) / (1.0 + SRGB_OFFSET), vec3(SRGB_GAMMA));
  return mix(c / SRGB_LINEAR_SLOPE, power, step(SRGB_ENCODED_LIMIT, c));
}
`;

/**
 * Interleaved gradient noise (Jimenez 2014): a per-pixel value in [0, 1) that varies quickly between neighbours, for
 * rotating sample patterns so that their structure turns into fine noise.
 */
export const PIXEL_NOISE = `
float pixelNoise(vec2 p) {
  const vec3 IGN = vec3(0.06711056, 0.00583715, 52.9829189);
  return fract(IGN.z * fract(dot(p, IGN.xy)));
}
`;

/**
 * The section (see `SectionPlane`): the points p with dot(uSection.xyz, p) > uSection.w are cut away. The plane of no
 * section has a zero normal and a positive offset, so that it keeps every point.
 */
export const SECTION = `
uniform vec4 uSection;
bool cutAway(vec3 world) {
  return dot(uSection.xyz, world) > uSection.w;
}
`;

/**
 * The caps of a section on the faces: the back face of a face of a solid, seen through the cut, is drawn flat in the
 * colour of caps; a face of a sheet has no inside and is not capped.
 *
 * # Preconditions
 * The shader includes `SECTION` before.
 */
export const SECTION_CAP = `
uniform vec3 uCapColor;
const uint SLOT_FLAG_SHEET = ${SLOT_FLAG_SHEET}u;
bool solidBack(uint flags) {
  return !gl_FrontFacing && (flags & SLOT_FLAG_SHEET) == 0u;
}
bool isCap(uint flags) {
  return uSection.xyz != vec3(0.0) && solidBack(flags);
}
// An opaque solid hides its inside. Slope-dependent polygon offset can otherwise place a steep outer
// triangle behind the inner wall at a thin rim. Glass passes still need both sides of the wall.
bool hiddenInterior(uint flags) {
  return uSection.xyz == vec3(0.0) && solidBack(flags);
}
`;

/** The vertex shader of a fullscreen pass: one triangle over the viewport, without vertex data. */
export const FULLSCREEN_VERTEX = `${HEADER}
const vec2 CORNERS[3] = vec2[3](vec2(-1.0, -1.0), vec2(3.0, -1.0), vec2(-1.0, 3.0));
void main() { gl_Position = vec4(CORNERS[gl_VertexID], 0.0, 1.0); }
`;
