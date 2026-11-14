// GLSL of the shaded faces: physically based shading in the studio light (image based, split sum), the key light with
// its soft shadow, ambient occlusion, the quadratic normal over each triangle, the relief of cosmetic threads and the
// tint of emphasized faces.
import { EMPHASIS_LEVELS } from '../../emphasis';
import { MATERIALS } from '../materials';
import { ATTRIBUTES, HEADER, MICROFACET, OUTPUT, PIXEL_NOISE, SLOT_STATE, THREAD_RELIEF } from './common';

/**
 * The normal laid quadratically over a triangle from the corner normals and the side corrections (see
 * `expandFaceCorners`): exact at the corners and at the sides' middles, so that large triangles over curved faces
 * shade without facets and mirrored highlights do not bend at their sides.
 */
const QUADRATIC_NORMAL = `
vec3 quadraticNormal(vec3 linear, vec3 side0, vec3 side1, vec3 side2, vec3 b) {
  return linear + 4.0 * (side0 * (b.x * b.y) + side1 * (b.y * b.z) + side2 * (b.z * b.x));
}
`;

/** The vertex shader of the shaded faces: world position, normal data and the face's state for the fragments. */
export const SURFACE_VERTEX = `${HEADER}
${ATTRIBUTES}
${SLOT_STATE}
uniform mat4 uViewProjection;
out vec3 vWorld;
out vec3 vNormal;
out vec3 vBarycentric;
flat out vec3 vSide0;
flat out vec3 vSide1;
flat out vec3 vSide2;
flat out uint vEmphasis;
flat out uint vMaterial;
flat out uint vThread;
void main() {
  // The records are three per triangle, in the order of its corners.
  int corner = gl_VertexID % 3;
  vBarycentric = vec3(corner == 0, corner == 1, corner == 2);
  vWorld = aPosition;
  vNormal = aNormal;
  vSide0 = aSide0;
  vSide1 = aSide1;
  vSide2 = aSide2;
  uvec4 state = slotState(aSlot);
  vEmphasis = state.x;
  vMaterial = state.y;
  vThread = slotThread(state);
  gl_Position = uViewProjection * vec4(aPosition, 1.0);
}
`;

/** The number of materials the shader receives. */
const MATERIAL_COUNT = MATERIALS.length;

/** Width of the shadow map in texels. */
export const SHADOW_MAP_SIZE = 2048;

/** The fragment shader of the shaded faces. */
export const SURFACE_FRAGMENT = `${HEADER}
${MICROFACET}
${OUTPUT}
${PIXEL_NOISE}
${QUADRATIC_NORMAL}
${THREAD_RELIEF}
in vec3 vWorld;
in vec3 vNormal;
in vec3 vBarycentric;
flat in vec3 vSide0;
flat in vec3 vSide1;
flat in vec3 vSide2;
flat in uint vEmphasis;
flat in uint vMaterial;
flat in uint vThread;

// The materials by index: linear base colour, metalness, perceptual roughness, reflectance at normal incidence.
const int MATERIAL_COUNT = ${MATERIAL_COUNT};
uniform vec3 uBaseColor[MATERIAL_COUNT];
uniform float uMetallic[MATERIAL_COUNT];
uniform float uRoughness[MATERIAL_COUNT];
uniform float uReflectance[MATERIAL_COUNT];

// The tint of emphasized faces by emphasis code, and how much of it shows head-on.
const int EMPHASIS_LEVELS = ${EMPHASIS_LEVELS};
uniform vec3 uTint[EMPHASIS_LEVELS];
uniform float uTintWeight[EMPHASIS_LEVELS];
uniform float uTintGrazing;

uniform mat4 uView;
uniform mat3 uViewRotation;
uniform float uEyeDistance;
uniform samplerCube uSpecular;
uniform samplerCube uIrradiance;
uniform float uSpecularLevels;
uniform sampler2D uReflectanceTable;
uniform sampler2DShadow uShadow;
uniform mat4 uShadowMatrix;
uniform float uShadowTexel;
uniform sampler2D uOcclusion;
uniform vec2 uViewport;
uniform vec3 uKeyDirection;
uniform vec3 uKeyColor;
uniform float uKeyRadius;
uniform float uExposure;
out vec4 outColor;

// The least GGX roughness: a perfect mirror would make the key light's highlight a single pixel.
const float MIN_ALPHA = 0.002;
// Normals that face away from the eye by rounding are turned towards it by this much (cosine).
const float MIN_FACING = 0.02;
// The least cosine to the eye, which keeps the reflectance table and the visibility finite.
const float MIN_NOV = 1e-4;
// How quickly reflections fade below the geometric horizon of the face.
const float HORIZON_FADE = 1.2;
// Contrast of the ambient occlusion on the indirect light.
const float OCCLUSION_EXPONENT = 1.35;
// Specular occlusion from ambient occlusion (Lagarde): how quickly rough reflections follow the occlusion.
const float SPECULAR_OCCLUSION_SHARPNESS = 16.0;
// The least directional albedo in the energy compensation of multiple scattering.
const float MIN_ALBEDO = 0.05;
// The key light's highlight is cut where the face turns away from the light by more than this cosine.
const float KEY_HORIZON = 0.05;
// How much the key light's size widens the lobe of its highlight (sphere light, representative point).
const float KEY_WIDENING = 0.5;
// Below this length the reflection runs through the key light's centre.
const float KEY_CENTER = 1e-5;
// The exponent of Schlick's Fresnel approximation.
const float SCHLICK_EXPONENT = 5.0;
// The mean of Schlick's Fresnel over the hemisphere is f0 + (1 − f0) / 21.
const float FRESNEL_MEAN_DIVISOR = 21.0;

// The soft shadow: a rotated Poisson disk of taps around the point, its radius in shadow texels, the depth bias in
// texels, and the offset of the point along its normal (in shadow texels, more where the light grazes the face).
const int SHADOW_TAPS = 12;
const vec2 POISSON_DISK[SHADOW_TAPS] = vec2[SHADOW_TAPS](
  vec2(-0.326, -0.406), vec2(-0.840, -0.074), vec2(-0.696, 0.457), vec2(-0.203, 0.621),
  vec2(0.962, -0.195), vec2(0.473, -0.480), vec2(0.519, 0.767), vec2(0.185, -0.893),
  vec2(0.507, 0.064), vec2(0.896, 0.412), vec2(-0.322, -0.933), vec2(-0.792, -0.598));
const float SHADOW_TEXEL_UV = 1.0 / ${SHADOW_MAP_SIZE}.0;
const float SHADOW_FILTER_RADIUS = 2.2;
const float SHADOW_DEPTH_BIAS = 0.5;
const float SHADOW_OFFSET_MIN = 1.2;
const float SHADOW_OFFSET_SLOPE = 2.5;

vec3 V;

float keyShadow(vec3 world, vec3 normal, vec3 light) {
  float nl = clamp(dot(normal, light), 0.0, 1.0);
  vec3 q = world + normal * uShadowTexel * (SHADOW_OFFSET_MIN + SHADOW_OFFSET_SLOPE * (1.0 - nl));
  vec4 s = uShadowMatrix * vec4(q, 1.0);
  if (s.z >= 1.0) return 1.0;
  float angle = 2.0 * PI * pixelNoise(gl_FragCoord.xy);
  mat2 R = mat2(cos(angle), sin(angle), -sin(angle), cos(angle));
  float lit = 0.0;
  for (int i = 0; i < SHADOW_TAPS; i++) {
    vec2 offset = R * POISSON_DISK[i] * SHADOW_TEXEL_UV * SHADOW_FILTER_RADIUS;
    lit += texture(uShadow, vec3(s.xy + offset, s.z - SHADOW_TEXEL_UV * SHADOW_DEPTH_BIAS));
  }
  return lit / float(SHADOW_TAPS);
}

vec3 fresnelSchlick(vec3 f0, float c) {
  return f0 + (1.0 - f0) * pow(1.0 - c, SCHLICK_EXPONENT);
}

// The key light's highlight: a sphere light by its representative point, the lobe widened by its size.
vec3 keySpecular(vec3 n, float alpha, vec3 f0) {
  vec3 r = reflect(-V, n);
  vec3 toCenter = dot(uKeyDirection, r) * r - uKeyDirection;
  float distanceToCenter = length(toCenter);
  float pull = distanceToCenter > KEY_CENTER ? clamp(uKeyRadius / distanceToCenter, 0.0, 1.0) : 0.0;
  vec3 L = normalize(uKeyDirection + toCenter * pull);
  float NoL = dot(n, L);
  if (NoL <= 0.0) return vec3(0.0);
  vec3 H = normalize(V + L);
  float NoV = max(dot(n, V), MIN_NOV), NoH = max(dot(n, H), 0.0), VoH = max(dot(V, H), 0.0);
  float wide = clamp(alpha + uKeyRadius * KEY_WIDENING, 0.0, 1.0);
  float normalization = (alpha * alpha) / (wide * wide);
  float D = distributionGgx(NoH, wide);
  float visibility = visibilitySmith(NoV, NoL, alpha);
  return D * visibility * normalization * fresnelSchlick(f0, VoH) * NoL;
}

void main() {
  int m = int(vMaterial);
  // The image is orthographic; shading sees it from an eye at a finite distance in front of every point, so that flat
  // faces catch gradients as in a photograph. The direction to the eye depends on the place in the image alone: an eye
  // at one point would lie inside the model once the view is zoomed in closer than the model is deep.
  vec3 pv = (uView * vec4(vWorld, 1.0)).xyz;
  V = normalize(vec3(-pv.xy, uEyeDistance));
  vec3 ng = normalize(quadraticNormal(vNormal, vSide0, vSide1, vSide2, vBarycentric));
  if (!gl_FrontFacing) ng = -ng;
  // The shading sees the relief of a thread; the shadow, which offsets along the normal, the face as it is.
  vec4 relief = threadRelief(vWorld, ng, vThread);

  float roughness = uRoughness[m];
  float alpha = max(roughness * roughness, MIN_ALPHA);
  vec3 n = normalize(uViewRotation * relief.xyz);
  vec3 ngv = n;
  if (dot(n, V) < MIN_FACING) n = normalize(n + V * (MIN_FACING - dot(n, V)));
  float NoV = max(dot(n, V), MIN_NOV);
  float prefilterRoughness = sqrt(alpha);
  vec3 R = reflect(-V, n);
  float horizon = clamp(1.0 + HORIZON_FADE * dot(R, ngv), 0.0, 1.0);

  vec3 base = uBaseColor[m] * relief.w;
  float metal = uMetallic[m];
  vec3 f0 = mix(vec3(uReflectance[m]), base, metal);
  vec3 diffuse = base * (1.0 - metal);
  vec2 table = texture(uReflectanceTable, vec2(NoV, prefilterRoughness)).rg;
  vec3 FssEss = f0 * table.x + table.y;
  float Ess = table.x + table.y;
  vec3 Favg = f0 + (1.0 - f0) / FRESNEL_MEAN_DIVISOR;
  vec3 Fms = FssEss * Favg / (1.0 - (1.0 - Ess) * Favg);
  // Ambient occlusion darkens the indirect light only; the key light has its shadow.
  float ao = texture(uOcclusion, gl_FragCoord.xy / uViewport).r;
  ao = pow(ao, OCCLUSION_EXPONENT);
  float occlusionExponent = exp2(-SPECULAR_OCCLUSION_SHARPNESS * prefilterRoughness - 1.0);
  float specularOcclusion = clamp(pow(NoV + ao, occlusionExponent) - 1.0 + ao, 0.0, 1.0);
  vec3 irradiance = texture(uIrradiance, n).rgb * ao;
  vec3 reflection = textureLod(uSpecular, R, prefilterRoughness * uSpecularLevels).rgb;
  vec3 specular = FssEss * reflection * horizon * horizon * specularOcclusion + Fms * (1.0 - Ess) * irradiance;
  vec3 kD = 1.0 - (FssEss + Fms * (1.0 - Ess));
  vec3 energy = 1.0 + f0 * (1.0 / max(Ess, MIN_ALBEDO) - 1.0);

  vec3 lightWorld = transpose(uViewRotation) * uKeyDirection;
  float shadow = keyShadow(vWorld, ng, lightWorld);
  float NoL = clamp(dot(n, uKeyDirection), 0.0, 1.0);
  vec3 keyDiffuse = diffuse / PI * NoL * uKeyColor * shadow;
  vec3 keyHighlight = keySpecular(n, alpha, f0) * energy * uKeyColor * shadow
    * step(0.0, dot(ngv, uKeyDirection) + KEY_HORIZON);

  vec3 color = diffuse * kD * irradiance + specular + keyDiffuse + keyHighlight;
  vec3 encoded = encodeSrgb(toneMapNeutral(color * uExposure));
  int e = int(vEmphasis);
  float tint = e == 0 ? 0.0 : uTintWeight[e] + uTintGrazing * (1.0 - NoV) * (1.0 - NoV);
  outColor = vec4(mix(encoded, uTint[e], tint), 1.0);
}
`;

/**
 * The fragment shader of the faces while the physically based shading is being compiled or the studio light is not
 * prefiltered yet, on the vertices of `SURFACE_VERTEX`: the base colour of the face's material lit by two lights fixed
 * to the view, as the translucent triangles are, and the tint of emphasis. Short, so that it is compiled first and the
 * model shows at once.
 */
export const PLAIN_FRAGMENT = `${HEADER}
${QUADRATIC_NORMAL}
${OUTPUT}
in vec3 vWorld;
in vec3 vNormal;
in vec3 vBarycentric;
flat in vec3 vSide0;
flat in vec3 vSide1;
flat in vec3 vSide2;
flat in uint vEmphasis;
flat in uint vMaterial;
flat in uint vThread;
const int MATERIAL_COUNT = ${MATERIAL_COUNT};
uniform vec3 uBaseColor[MATERIAL_COUNT];
const int EMPHASIS_LEVELS = ${EMPHASIS_LEVELS};
uniform vec3 uTint[EMPHASIS_LEVELS];
uniform float uTintWeight[EMPHASIS_LEVELS];
uniform mat3 uViewRotation;
out vec4 outColor;
// The light upper left in front, a weaker fill lower right, and the ambient light, as for translucent triangles.
const vec3 MAIN_LIGHT = vec3(-0.35, 0.55, 0.75);
const vec3 FILL_LIGHT = vec3(0.6, -0.2, 0.5);
const float AMBIENT = 0.35;
const float MAIN_STRENGTH = 0.55;
const float FILL_STRENGTH = 0.2;
void main() {
  vec3 n = normalize(uViewRotation * quadraticNormal(vNormal, vSide0, vSide1, vSide2, vBarycentric));
  if (!gl_FrontFacing) n = -n;
  float lit = AMBIENT + MAIN_STRENGTH * max(dot(n, normalize(MAIN_LIGHT)), 0.0)
    + FILL_STRENGTH * max(dot(n, normalize(FILL_LIGHT)), 0.0);
  vec3 encoded = encodeSrgb(uBaseColor[int(vMaterial)] * lit);
  int e = int(vEmphasis);
  outColor = vec4(mix(encoded, uTint[e], e == 0 ? 0.0 : uTintWeight[e]), 1.0);
}
`;

/** The vertex shader of the depth-only passes (the shadow map): positions only. */
export const DEPTH_VERTEX = `${HEADER}
${ATTRIBUTES}
uniform mat4 uViewProjection;
void main() { gl_Position = uViewProjection * vec4(aPosition, 1.0); }
`;

/** The fragment shader of the depth-only passes. */
export const DEPTH_FRAGMENT = `${HEADER}
void main() {}
`;

/** The vertex shader of plainly lit translucent triangles (those of debug values): normal data in view space. */
export const TRANSLUCENT_VERTEX = `${HEADER}
${ATTRIBUTES}
uniform mat4 uViewProjection;
uniform mat4 uView;
out vec3 vNormal;
out vec3 vBarycentric;
flat out vec3 vSide0;
flat out vec3 vSide1;
flat out vec3 vSide2;
void main() {
  int corner = gl_VertexID % 3;
  vBarycentric = vec3(corner == 0, corner == 1, corner == 2);
  mat3 rotation = mat3(uView);
  vNormal = rotation * aNormal;
  vSide0 = rotation * aSide0;
  vSide1 = rotation * aSide1;
  vSide2 = rotation * aSide2;
  gl_Position = uViewProjection * vec4(aPosition, 1.0);
}
`;

/**
 * The fragment shader of plainly lit translucent triangles: a flat colour lit by two lights fixed to the view and a
 * little from above, with a soft highlight, at the given opacity.
 */
export const TRANSLUCENT_FRAGMENT = `${HEADER}
${QUADRATIC_NORMAL}
in vec3 vNormal;
in vec3 vBarycentric;
flat in vec3 vSide0;
flat in vec3 vSide1;
flat in vec3 vSide2;
uniform vec3 uColor;
uniform float uOpacity;
out vec4 outColor;
// The main light upper left in front, a weaker fill lower right; their strengths, the ambient light and the light
// from above.
const vec3 MAIN_LIGHT = vec3(-0.35, 0.55, 0.75);
const vec3 FILL_LIGHT = vec3(0.6, -0.2, 0.5);
const float AMBIENT = 0.28;
const float MAIN_STRENGTH = 0.62;
const float FILL_STRENGTH = 0.22;
const float SKY_STRENGTH = 0.08;
// The highlight of the main light: its sharpness (Blinn-Phong exponent) and strength.
const float HIGHLIGHT_EXPONENT = 48.0;
const float HIGHLIGHT_STRENGTH = 0.35;
void main() {
  vec3 n = normalize(quadraticNormal(vNormal, vSide0, vSide1, vSide2, vBarycentric));
  if (!gl_FrontFacing) n = -n;
  vec3 main = normalize(MAIN_LIGHT);
  float d = AMBIENT + MAIN_STRENGTH * max(dot(n, main), 0.0) + FILL_STRENGTH * max(dot(n, normalize(FILL_LIGHT)), 0.0)
    + SKY_STRENGTH * max(n.y, 0.0);
  vec3 h = normalize(main + vec3(0.0, 0.0, 1.0));
  float s = pow(max(dot(n, h), 0.0), HIGHLIGHT_EXPONENT) * HIGHLIGHT_STRENGTH;
  outColor = vec4(uColor * d + vec3(s), uOpacity);
}
`;

/**
 * The vertex shader of a ghost: world position and normal data, so that the fragments can lay the relief of a cosmetic
 * thread over the face, and the thread of the face's slot.
 */
export const GHOST_VERTEX = `${HEADER}
${ATTRIBUTES}
${SLOT_STATE}
uniform mat4 uViewProjection;
out vec3 vWorld;
out vec3 vNormal;
out vec3 vBarycentric;
flat out vec3 vSide0;
flat out vec3 vSide1;
flat out vec3 vSide2;
flat out uint vThread;
void main() {
  int corner = gl_VertexID % 3;
  vBarycentric = vec3(corner == 0, corner == 1, corner == 2);
  vWorld = aPosition;
  vNormal = aNormal;
  vSide0 = aSide0;
  vSide1 = aSide1;
  vSide2 = aSide2;
  vThread = slotThread(slotState(aSlot));
  gl_Position = uViewProjection * vec4(aPosition, 1.0);
}
`;

/**
 * The fragment shader of a ghost, on the vertices of `GHOST_VERTEX`: a colour lit softly from the view, more
 * opaque towards the silhouette like a glass, with a soft highlight. It does not depend on what lies behind the ghost,
 * so that it has no line where it passes through the model.
 */
export const GHOST_FRAGMENT = `${HEADER}
${QUADRATIC_NORMAL}
${THREAD_RELIEF}
in vec3 vWorld;
in vec3 vNormal;
in vec3 vBarycentric;
flat in vec3 vSide0;
flat in vec3 vSide1;
flat in vec3 vSide2;
flat in uint vThread;
uniform mat4 uView;
uniform vec3 uColor;
uniform float uOpacityFacing;
uniform float uOpacityGrazing;
out vec4 outColor;
// The light upper left in front. The colour keeps its full strength where the light falls in, and most of it elsewhere,
// so that the hue stays clean; the highlight is its reflection (Blinn-Phong exponent, strength).
const vec3 LIGHT = vec3(-0.35, 0.55, 0.75);
const float SHADED_STRENGTH = 0.78;
const float HIGHLIGHT_EXPONENT = 32.0;
const float HIGHLIGHT_STRENGTH = 0.28;
// How fast the opacity rises towards the silhouette: only near it, so that most of a face stays clear.
const float GRAZING_EXPONENT = 2.5;
void main() {
  vec3 world = normalize(quadraticNormal(vNormal, vSide0, vSide1, vSide2, vBarycentric));
  if (!gl_FrontFacing) world = -world;
  mat3 rotation = mat3(uView);
  vec3 face = normalize(rotation * world);
  // The light sees the relief of a thread; the opacity, which grows towards the silhouette, the face as it is.
  vec4 relief = threadRelief(vWorld, world, vThread);
  vec3 n = normalize(rotation * relief.xyz);
  vec3 light = normalize(LIGHT);
  float lit = mix(SHADED_STRENGTH, 1.0, max(dot(n, light), 0.0)) * relief.w;
  float highlight = pow(max(dot(n, normalize(light + vec3(0.0, 0.0, 1.0))), 0.0), HIGHLIGHT_EXPONENT);
  float grazing = pow(1.0 - abs(face.z), GRAZING_EXPONENT);
  outColor = vec4(uColor * lit + vec3(highlight * HIGHLIGHT_STRENGTH), mix(uOpacityFacing, uOpacityGrazing, grazing));
}
`;

/** The vertex shader of the view-space normals for the ambient occlusion. */
export const NORMAL_VERTEX = `${HEADER}
${ATTRIBUTES}
uniform mat4 uViewProjection;
uniform mat4 uView;
out vec3 vNormal;
void main() {
  vNormal = mat3(uView) * aNormal;
  gl_Position = uViewProjection * vec4(aPosition, 1.0);
}
`;

/** The fragment shader of the view-space normals, encoded into [0, 1]. */
export const NORMAL_FRAGMENT = `${HEADER}
in vec3 vNormal;
out vec4 outColor;
void main() {
  vec3 n = normalize(vNormal);
  if (!gl_FrontFacing) n = -n;
  outColor = vec4(n * 0.5 + 0.5, 1.0);
}
`;
