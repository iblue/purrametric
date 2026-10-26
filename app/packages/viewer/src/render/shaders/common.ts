// GLSL shared by the shaders: the version header, the fixed attribute locations, the microfacet model, sampling of the
// hemisphere, the slot states, tone mapping and the sRGB encoding of the output.

/** The attribute locations, fixed in every vertex shader, so that one vertex array serves all programs. */
export const ATTRIBUTE_POSITION = 0;
export const ATTRIBUTE_NORMAL = 1;
export const ATTRIBUTE_SIDE_0 = 2;
export const ATTRIBUTE_SIDE_1 = 3;
export const ATTRIBUTE_SIDE_2 = 4;
export const ATTRIBUTE_SLOT = 5;
/** The end of a line segment; its start is at `ATTRIBUTE_POSITION`. */
export const ATTRIBUTE_SEGMENT_END = 6;

/**
 * The width of the textures that hold the slot states, in texels; a view with more slots uses more rows. WebGL2
 * guarantees textures twice as wide.
 */
export const SLOT_TEXTURE_WIDTH = 1024;

/** The header of every shader: GLSL ES 3.00 with high precision, which the depth and normal computations need. */
export const HEADER = `#version 300 es
precision highp float;
precision highp int;
precision highp usampler2D;
precision highp sampler2DShadow;
`;

/** The attribute declarations of the vertex shaders, at their fixed locations. */
export const ATTRIBUTES = `
layout(location = ${ATTRIBUTE_POSITION}) in vec3 aPosition;
layout(location = ${ATTRIBUTE_NORMAL}) in vec3 aNormal;
layout(location = ${ATTRIBUTE_SIDE_0}) in vec3 aSide0;
layout(location = ${ATTRIBUTE_SIDE_1}) in vec3 aSide1;
layout(location = ${ATTRIBUTE_SIDE_2}) in vec3 aSide2;
layout(location = ${ATTRIBUTE_SLOT}) in float aSlot;
`;

/**
 * The state of an object by its slot: x the emphasis code, y the material index. Used in vertex shaders, so that a
 * triangle fetches it once per corner rather than once per pixel.
 */
export const SLOT_STATE = `
uniform usampler2D uSlotStates;
const int SLOT_TEXTURE_WIDTH = ${SLOT_TEXTURE_WIDTH};
uvec2 slotState(float slot) {
  int s = int(slot + 0.5);
  return texelFetch(uSlotStates, ivec2(s % SLOT_TEXTURE_WIDTH, s / SLOT_TEXTURE_WIDTH), 0).xy;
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

/** The vertex shader of a fullscreen pass: one triangle over the viewport, without vertex data. */
export const FULLSCREEN_VERTEX = `${HEADER}
const vec2 CORNERS[3] = vec2[3](vec2(-1.0, -1.0), vec2(3.0, -1.0), vec2(-1.0, 3.0));
void main() { gl_Position = vec4(CORNERS[gl_VertexID], 0.0, 1.0); }
`;
