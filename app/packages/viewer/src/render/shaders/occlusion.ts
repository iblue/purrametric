// GLSL of the screen-space ambient occlusion: occlusion from a hemisphere of samples around each point of the depth
// image, then a blur that respects depth edges.
import { HEADER, PIXEL_NOISE } from './common';

/** The number of hemisphere samples per pixel. */
export const OCCLUSION_SAMPLES = 16;

/** Occlusion from the view-space normals and depths at half resolution. */
export const OCCLUSION_FRAGMENT = `${HEADER}
${PIXEL_NOISE}
uniform sampler2D uNormals;
uniform sampler2D uDepth;
uniform vec2 uSize;
uniform float uHalfWidth;
uniform float uHalfHeight;
uniform float uReach;
uniform float uRadius;
const int SAMPLES = ${OCCLUSION_SAMPLES};
uniform vec3 uKernel[SAMPLES];
out vec4 outColor;
// A sample counts as occluded only this share of the radius behind the depth there, against self-occlusion.
const float DEPTH_BIAS = 0.03;
// Keeps the range check finite where depths coincide.
const float MIN_DEPTH_GAP = 1e-6;
// Keeps the tangent finite where the random direction is parallel to the normal.
const float TANGENT_GUARD = 1e-5;
vec3 viewPosition(vec2 uv, float depth) {
  return vec3((uv * 2.0 - 1.0) * vec2(uHalfWidth, uHalfHeight), -(depth * 2.0 - 1.0) * uReach);
}
void main() {
  vec2 uv = gl_FragCoord.xy / uSize;
  float depth = texture(uDepth, uv).r;
  if (depth >= 1.0) { outColor = vec4(1.0); return; }
  vec3 P = viewPosition(uv, depth);
  vec3 n = normalize(texture(uNormals, uv).xyz * 2.0 - 1.0);
  float angle = 2.0 * 3.14159265359 * pixelNoise(gl_FragCoord.xy);
  vec3 r = vec3(cos(angle), sin(angle), 0.0);
  vec3 t = normalize(r - n * dot(r, n) + vec3(TANGENT_GUARD));
  mat3 F = mat3(t, cross(n, t), n);
  float occlusion = 0.0;
  for (int i = 0; i < SAMPLES; i++) {
    vec3 S = P + F * uKernel[i] * uRadius;
    vec2 q = S.xy / vec2(uHalfWidth, uHalfHeight) * 0.5 + 0.5;
    float z = -(texture(uDepth, q).r * 2.0 - 1.0) * uReach;
    float range = smoothstep(0.0, 1.0, uRadius / max(abs(P.z - z), MIN_DEPTH_GAP));
    occlusion += step(S.z + uRadius * DEPTH_BIAS, z) * range;
  }
  outColor = vec4(vec3(1.0 - occlusion / float(SAMPLES)), 1.0);
}
`;

/** A 4×4 blur of the occlusion that weights neighbours by how near their depth is. */
export const BLUR_FRAGMENT = `${HEADER}
uniform sampler2D uOcclusion;
uniform sampler2D uDepth;
uniform vec2 uSize;
uniform float uReach;
out vec4 outColor;
// The half width of the blur in texels, and how sharply a difference of depth (relative to a hundredth of the reach)
// cuts a neighbour off.
const int BLUR_HALF = 2;
const float DEPTH_SHARPNESS = 40.0;
const float DEPTH_UNIT_SHARE = 0.01;
const float MIN_WEIGHT = 1e-5;
const float MIN_DEPTH_UNIT = 1e-6;
void main() {
  vec2 texel = 1.0 / uSize, uv = gl_FragCoord.xy * texel;
  float center = texture(uDepth, uv).r * uReach;
  float unit = max(uReach * DEPTH_UNIT_SHARE, MIN_DEPTH_UNIT);
  float sum = 0.0, weight = 0.0;
  for (int y = -BLUR_HALF; y < BLUR_HALF; y++) {
    for (int x = -BLUR_HALF; x < BLUR_HALF; x++) {
      vec2 q = uv + (vec2(x, y) + 0.5) * texel;
      float k = exp(-abs(texture(uDepth, q).r * uReach - center) * DEPTH_SHARPNESS / unit);
      sum += texture(uOcclusion, q).r * k;
      weight += k;
    }
  }
  outColor = vec4(vec3(sum / max(weight, MIN_WEIGHT)), 1.0);
}
`;
