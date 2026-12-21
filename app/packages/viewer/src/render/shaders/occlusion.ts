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

/** A depth-weighted box blur. Depth and occlusion come from the same texel, including the centre at full weight. */
export const BLUR_FRAGMENT = `${HEADER}
uniform sampler2D uOcclusion;
uniform sampler2D uDepth;
uniform vec2 uSize;
uniform float uReach;
out vec4 outColor;
// A box four texels wide centred on a texel covers half of each outermost texel along either axis.
const int BLUR_HALF = 2;
const float BORDER_COVERAGE = 0.5;
// How sharply a difference of depth relative to a hundredth of the reach cuts a neighbour off.
const float DEPTH_SHARPNESS = 40.0;
const float DEPTH_UNIT_SHARE = 0.01;
const float MIN_DEPTH_UNIT = 1e-6;
void main() {
  ivec2 pixel = ivec2(gl_FragCoord.xy);
  ivec2 last = ivec2(uSize) - 1;
  float center = texelFetch(uDepth, pixel, 0).r * uReach;
  float unit = max(uReach * DEPTH_UNIT_SHARE, MIN_DEPTH_UNIT);
  float sum = 0.0, weight = 0.0;
  for (int y = -BLUR_HALF; y <= BLUR_HALF; y++) {
    float row = abs(y) == BLUR_HALF ? BORDER_COVERAGE : 1.0;
    for (int x = -BLUR_HALF; x <= BLUR_HALF; x++) {
      ivec2 q = clamp(pixel + ivec2(x, y), ivec2(0), last);
      float coverage = row * (abs(x) == BLUR_HALF ? BORDER_COVERAGE : 1.0);
      float gap = abs(texelFetch(uDepth, q, 0).r * uReach - center);
      float k = coverage * exp(-gap * DEPTH_SHARPNESS / unit);
      sum += texelFetch(uOcclusion, q, 0).r * k;
      weight += k;
    }
  }
  // The centre contributes one even when all other depths are outside the blur.
  outColor = vec4(vec3(sum / weight), 1.0);
}
`;
