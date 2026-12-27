// GLSL of the shaded faces: physically based shading in the studio light (image based, split sum), the key light with
// its soft shadow, ambient occlusion, the quadratic normal over each triangle, the relief of cosmetic threads, the
// looks of the faces (their records in the look table, with the patterns, clear coats, anisotropic reflections,
// flakes and glass of the variants that need them) and the tint of emphasized faces.
import { EMPHASIS_LEVELS } from '../../emphasis';
import {
  ATTRIBUTE_VALUES,
  ATTRIBUTES,
  DEPTH_STEPS,
  HEADER,
  MICROFACET,
  OUTPUT,
  PIXEL_NOISE,
  PLACED_STATE,
  PLACEMENT,
  SECTION,
  SECTION_CAP,
  SLOT_STATE,
  TABLE_TEXEL,
  THREAD_RELIEF,
} from './common';
import { SMOOTH_GLASS_ROUGHNESS } from '../looks';
import { FACE_OVERLAP, SURFACE_DEPTH } from './overlap';
import { featureDefines, LOOK_NOISE, LOOK_PATTERNS, LOOK_TABLE } from './looks';

/**
 * The normal laid quadratically over a triangle from the corner normals and the side corrections (see
 * `expandFaceCorners`): exact at the corners and at the sides' middles, so that large triangles over curved faces
 * shade without facets and mirrored highlights do not bend at their sides.
 */
export const QUADRATIC_NORMAL = `
vec3 quadraticNormal(vec3 linear, vec3 side0, vec3 side1, vec3 side2, vec3 b) {
  return linear + 4.0 * (side0 * (b.x * b.y) + side1 * (b.y * b.z) + side2 * (b.z * b.x));
}
`;

/**
 * What the vertices of the faces hand on for a face analysis beside the surface: nothing, the values of the corner (see
 * `CornerValueBuffer`), or where the values of the triangle lie (see `LatticeTextures`).
 */
export type VertexValues = 'none' | 'corners' | 'lattice';

/** The declarations for each kind of values. */
const VALUE_DECLARATIONS: Readonly<Record<VertexValues, string>> = {
  none: '',
  corners: `layout(location = ${ATTRIBUTE_VALUES}) in vec3 aValues;\nout vec3 vValues;`,
  lattice: `uniform usampler2D uLatticeTriangles;
// 1 + the number of the first node of the triangle, 0 for one without values; its level.
flat out uvec2 vLattice;
// The weights of the corners at a place of the pixel the triangle covers: the middle of the pixel may lie beyond it.
centroid out vec3 vPlace;`,
};

/** The statements that hand on each kind of values. */
const VALUE_STATEMENTS: Readonly<Record<VertexValues, string>> = {
  none: '',
  corners: 'vValues = aValues;',
  lattice: `int triangle = gl_VertexID / 3;
  // Beyond the rows of the table lie triangles without values, as in a view that has none.
  ivec2 texel = ivec2(triangle % SLOT_TEXTURE_WIDTH, triangle / SLOT_TEXTURE_WIDTH);
  vLattice = texel.y < textureSize(uLatticeTriangles, 0).y ? texelFetch(uLatticeTriangles, texel, 0).xy : uvec2(0);
  vPlace = vBarycentric;`,
};

/**
 * The vertex shader of the faces: world position, normal data, the sags of the triangle's sides (`vSag`, in the order
 * of the sides) and the face's state for the fragments. Its position is
 * invariant, so that the passes of glass, which compare depths across programs, see the same depths. For a face analysis
 * it also hands on `values`, as `vValues` or as `vLattice` and `vPlace`.
 */
export function faceVertex(values: VertexValues): string {
  return `${HEADER}
${ATTRIBUTES}
${SLOT_STATE}
${PLACEMENT}
${PLACED_STATE}
${VALUE_DECLARATIONS[values]}
invariant gl_Position;
uniform mat4 uViewProjection;
out vec3 vWorld;
out vec3 vNormal;
out vec3 vBarycentric;
flat out vec3 vSide0;
flat out vec3 vSide1;
flat out vec3 vSide2;
flat out vec3 vSag;
flat out uint vEmphasis;
flat out uint vLook;
flat out uint vThread;
flat out uint vFlags;
void main() {
  // The records are three per triangle, in the order of its corners.
  int corner = gl_VertexID % 3;
  vBarycentric = vec3(corner == 0, corner == 1, corner == 2);
  vWorld = placed(aPosition);
  vNormal = turned(aNormal);
  vSide0 = turned(aSide0.xyz);
  vSide1 = turned(aSide1.xyz);
  vSide2 = turned(aSide2.xyz);
  vSag = vec3(aSide0.w, aSide1.w, aSide2.w);
  uvec4 state = placedState(aSlot);
  vEmphasis = state.x;
  vLook = state.y;
  vThread = slotThread(state);
  vFlags = state.w;
  ${VALUE_STATEMENTS[values]}
  gl_Position = uViewProjection * vec4(vWorld, 1.0);
}
`;
}

/** The vertex shader of the shaded faces: see `faceVertex`. */
export const SURFACE_VERTEX = faceVertex('none');

/** The inputs of the fragment shaders on the vertices of `SURFACE_VERTEX`. */
export const SURFACE_INPUTS = `
in vec3 vWorld;
in vec3 vNormal;
in vec3 vBarycentric;
flat in vec3 vSide0;
flat in vec3 vSide1;
flat in vec3 vSide2;
flat in vec3 vSag;
flat in uint vEmphasis;
flat in uint vLook;
flat in uint vThread;
flat in uint vFlags;
`;

/** Width of the shadow map in texels. */
export const SHADOW_MAP_SIZE = 2048;

/**
 * The passes of the shading of faces with transmission (`uGlassPass`): the opaque faces (and the caps, also of glass),
 * a layer of glass peeled behind the nearest glass, the nearest glass. See `GlassPass`.
 */
export const GLASS_PASS_OPAQUE = 0;
export const GLASS_PASS_PEELED = 1;
export const GLASS_PASS_NEAREST = 2;

/**
 * The polygon offset of the shaded faces (slope factor, constant units): pushed back a little, so that their edges and
 * the regions on them win the depth test.
 */
export const FACE_OFFSET_FACTOR = 1;
export const FACE_OFFSET_UNITS = 1;

/**
 * Which fragments of the faces are drawn as glass: those of faces whose look transmits light, but for the caps of
 * glass, which are drawn as the caps of opaque solids are. A cap of glass is a back face of a solid that is the nearest
 * glass at its pixel: nothing of its body lies in front of it, so that the eye reaches it only through the cut. (A cut
 * glass seen through another glass is thus drawn as glass, not capped: one depth per pixel cannot tell the bodies
 * apart.)
 *
 * # Preconditions
 * The shader includes `SECTION`, `SECTION_CAP`, `TABLE_TEXEL` and `LOOK_TABLE` before; `uNearGlass` holds the depth of
 * the nearest glass of the frame wherever a cap of glass is asked for.
 */
export const GLASS_SELECTION = `
uniform sampler2D uNearGlass;
// The change of the depth to the next pixel: called in uniform control flow, before any fragment is discarded.
float depthStep() {
  return fwidth(gl_FragCoord.z);
}
// The slack of comparisons between depths of glass, all drawn without polygon offset, in window depth, against
// rounding: a constant and half the change of the depth to the next pixel.
const float NEAR_GLASS_SLACK = 2e-6;
float glassSlack(float depthChange) {
  return NEAR_GLASS_SLACK + 0.5 * depthChange;
}
float nearGlassDepth() {
  return texelFetch(uNearGlass, ivec2(gl_FragCoord.xy), 0).r;
}
bool transmitsLight(uint look) {
  return lookTexel(look, 2).x > 0.0;
}
// A cap is compared with the nearest glass also across the polygon offset of the opaque pass, which may push its depth
// back by that much.
const float FACE_OFFSET_FACTOR = ${FACE_OFFSET_FACTOR}.0;
const float FACE_OFFSET_DEPTH = ${FACE_OFFSET_UNITS}.0 / ${DEPTH_STEPS}.0;
bool drawnAsGlass(uint look, uint flags, float depthChange) {
  float capSlack = glassSlack(depthChange) + FACE_OFFSET_FACTOR * depthChange + FACE_OFFSET_DEPTH;
  return transmitsLight(look) && !(isCap(flags) && gl_FragCoord.z <= nearGlassDepth() + capSlack);
}
`;

/** The tint of emphasized faces by emphasis code, and how much of it shows head-on. */
const EMPHASIS_TINT = `
const int EMPHASIS_LEVELS = ${EMPHASIS_LEVELS};
uniform vec3 uTint[EMPHASIS_LEVELS];
uniform float uTintWeight[EMPHASIS_LEVELS];
`;

/**
 * The fragment shader of the shaded faces in the variant with the features of `key` (see `featureKey`): the empty
 * key is the plain physically based shading, which draws every look without its pattern, clear coat, flakes and glass.
 * Opaque faces of different bodies that lie on each other are shown in stripes of both (see `FACE_OVERLAP`).
 *
 * With transmission, the variant draws in passes (see `uGlassPass` and `GlassPass`): the opaque pass leaves the glass
 * out; each peeled pass draws the farthest glass in front of the surface behind (`uBackGlass`) and behind the nearest
 * glass, the nearest pass only the nearest glass, each over the image of what lies behind it (`uScene`), refracted
 * through the glass and absorbed along the path to the next surface behind.
 */
export function surfaceFragment(key: string): string {
  return `${HEADER}${featureDefines(key)}
${MICROFACET}
${OUTPUT}
${PIXEL_NOISE}
${QUADRATIC_NORMAL}
${TABLE_TEXEL}
${THREAD_RELIEF}
${LOOK_TABLE}
${LOOK_NOISE}
${LOOK_PATTERNS}
${SURFACE_INPUTS}
${EMPHASIS_TINT}
${SECTION}
${SECTION_CAP}
${SURFACE_DEPTH}
${FACE_OVERLAP}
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
// The strength of the studio's light, a factor on its irradiance and its reflections.
uniform float uEnvironment;
#if defined(LOOK_TRANSMISSION)
${GLASS_SELECTION}
// The pass (see GLASS_PASS_OPAQUE), the image of what lies behind the glass drawn, the depth of the surface behind it
// (of a peeled layer: the layer drawn before), the depth range in millimetres per unit of window depth, and the world
// size of the view.
const int GLASS_PASS_OPAQUE = ${GLASS_PASS_OPAQUE};
const int GLASS_PASS_NEAREST = ${GLASS_PASS_NEAREST};
uniform int uGlassPass;
uniform sampler2D uScene;
uniform sampler2D uBackGlass;
uniform float uDepthRange;
uniform vec2 uViewSize;
#endif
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
// The least footprint of a pixel on the surface, in millimetres, against a division by zero.
const float MIN_FOOTPRINT = 1e-6;
// Subsurface scattering of translucent plastics and stones: how far the key light wraps around the terminator per
// unit of scattering, and how much more saturated the light comes out of the material.
const float WRAP_PER_SCATTERING = 0.6;
const float SATURATION_FLOOR = 1e-4;
const float MIN_PEAK = 1e-3;
// The reflectance of a clear coat (a lacquer of index 1.5) at normal incidence.
const float CLEARCOAT_REFLECTANCE = 0.04;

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

// The anisotropic GGX distribution and Smith visibility, with the roughness at along t and ab along b.
float distributionGgxAnisotropic(float at, float ab, float ToH, float BoH, float NoH) {
  float a2 = at * ab;
  vec3 v = vec3(ab * ToH, at * BoH, a2 * NoH);
  float w = a2 / dot(v, v);
  return a2 * w * w / PI;
}
float visibilitySmithAnisotropic(float at, float ab, vec3 t, vec3 b, vec3 v, vec3 l, float NoV, float NoL) {
  float lv = NoL * length(vec3(at * dot(t, v), ab * dot(b, v), NoV));
  float ll = NoV * length(vec3(at * dot(t, l), ab * dot(b, l), NoL));
  return 0.5 / (lv + ll);
}

// The key light's highlight: a sphere light by its representative point, the lobe widened by its size; anisotropic
// with the roughness at along t and ab along b (the same for an isotropic surface).
vec3 keySpecular(vec3 n, vec3 t, vec3 b, float at, float ab, vec3 f0) {
  vec3 r = reflect(-V, n);
  vec3 toCenter = dot(uKeyDirection, r) * r - uKeyDirection;
  float distanceToCenter = length(toCenter);
  float pull = distanceToCenter > KEY_CENTER ? clamp(uKeyRadius / distanceToCenter, 0.0, 1.0) : 0.0;
  vec3 L = normalize(uKeyDirection + toCenter * pull);
  float NoL = dot(n, L);
  if (NoL <= 0.0) return vec3(0.0);
  vec3 H = normalize(V + L);
  float NoV = max(dot(n, V), MIN_NOV), NoH = max(dot(n, H), 0.0), VoH = max(dot(V, H), 0.0);
  float wideT = clamp(at + uKeyRadius * KEY_WIDENING, 0.0, 1.0);
  float wideB = clamp(ab + uKeyRadius * KEY_WIDENING, 0.0, 1.0);
  float normalization = (at * ab) / (wideT * wideB);
#if defined(LOOK_ANISOTROPY)
  float D = distributionGgxAnisotropic(wideT, wideB, dot(t, H), dot(b, H), NoH);
  float visibility = visibilitySmithAnisotropic(at, ab, t, b, V, L, NoV, NoL);
#else
  float D = distributionGgx(NoH, wideT);
  float visibility = visibilitySmith(NoV, NoL, at);
#endif
  return D * visibility * normalization * fresnelSchlick(f0, VoH) * NoL;
}

vec3 reflection(vec3 R, float roughness) {
  return textureLod(uSpecular, R, roughness * uSpecularLevels).rgb * uEnvironment;
}

#if defined(LOOK_TRANSMISSION)
// Rays leaving the glass nearly along the screen are cut at this cosine to the view, so that they do not reach across
// it; the thickness the refraction bends over is at most this share of the depth range.
const float MIN_RAY_COSINE = 0.35;
const float MAX_BEND_SHARE = 0.01;
// How strongly the refraction displaces the image behind, entering and leaving the glass (chosen by eye, as the real
// displacement depends on what lies how far behind).
const float ENTER_BEND = 2.2;
const float LEAVE_BEND = 1.2;
// Without dispersion, the index still differs a little per colour, so that edges of glass show a faint fringe.
const float MIN_DISPERSION = 0.012;
// A rough glass blurs the image behind: the mip level per unit of roughness and its offset; smooth below this.
const float BLUR_LEVELS = 6.0;
const float BLUR_OFFSET = 0.5;
const float SMOOTH_GLASS = ${SMOOTH_GLASS_ROUGHNESS};
// Where the glass is seen edge on it darkens by this much, from this cosine to the view down to that one.
const float GRAZING_DARKENING = 0.85;
const float GRAZING_START = 0.45;
const float GRAZING_END = 0.05;
// The least roughness of the reflections inside the glass, which mirror a room the studio does not model.
const float MIN_INNER_ROUGHNESS = 0.05;
// The least attenuation colour, which keeps its logarithm finite.
const float MIN_ATTENUATION_COLOR = 1e-3;
#endif

void main() {
  // The derivatives first: the patterns branch per fragment, and fragments are discarded.
  pixelStepX = dFdx(vWorld);
  pixelStepY = dFdy(vWorld);
  vec4 m0 = lookTexel(vLook, 0), m1 = lookTexel(vLook, 1), m2 = lookTexel(vLook, 2), m3 = lookTexel(vLook, 3);
  vec4 m4 = lookTexel(vLook, 4), m5 = lookTexel(vLook, 5), m6 = lookTexel(vLook, 6);
#if defined(LOOK_TRANSMISSION)
  float depthChange = depthStep();
  float depthSlack = glassSlack(depthChange);
  bool glass = drawnAsGlass(vLook, vFlags, depthChange);
  if (glass != (uGlassPass != GLASS_PASS_OPAQUE)) discard;
  vec2 screen = gl_FragCoord.xy / uViewport;
  ivec2 texel = ivec2(gl_FragCoord.xy);
  if (glass) {
    // The nearest pass draws the nearest glass; a peeled one what lies between it and the layer drawn before.
    float nearest = nearGlassDepth();
    float behindLayer = texelFetch(uBackGlass, texel, 0).r;
    bool drawn = uGlassPass == GLASS_PASS_NEAREST
      ? gl_FragCoord.z <= nearest + depthSlack
      : gl_FragCoord.z > nearest + depthSlack && gl_FragCoord.z < behindLayer - depthSlack;
    if (!drawn) discard;
  }
#endif
  if (cutAway(vWorld)) discard;
#if !defined(LOOK_TRANSMISSION)
  if (hiddenInterior(vFlags)) discard;
#endif
  bool cap = isCap(vFlags);
#if defined(LOOK_TRANSMISSION)
  // A back face of glass behind a face of its body is seen through it, not through the cut.
  cap = cap && !glass;
#endif
  if (cap) {
    outColor = vec4(uCapColor, 1.0);
    return;
  }
  footprint = max(max(length(pixelStepX), length(pixelStepY)), MIN_FOOTPRINT);
  // The image is orthographic; shading sees it from an eye at a finite distance in front of every point, so that flat
  // faces catch gradients as in a photograph. The direction to the eye depends on the place in the image alone: an eye
  // at one point would lie inside the model once the view is zoomed in closer than the model is deep.
  vec3 pv = (uView * vec4(vWorld, 1.0)).xyz;
  V = normalize(vec3(-pv.xy, uEyeDistance));
  vec3 ng = normalize(quadraticNormal(vNormal, vSide0, vSide1, vSide2, vBarycentric));
  // Where faces of two bodies lie on each other, the stripe of the pixel shows this fragment or hides it. It is
  // discarded only at the end, after everything that takes derivatives.
  float shown = overlapShare(surfaceDepth(vWorld, ng, vSag, vBarycentric), bodyNumber(vFlags));
  bool front = gl_FrontFacing;
#if defined(LOOK_TRANSMISSION)
  // Glass takes no part: it lies over the image of what is behind it.
  if (glass) shown = 1.0;
  // Glass is entered or left by the smooth normal: at silhouettes the winding of the facets alternates.
  if (glass) front = dot(uViewRotation * ng, V) > 0.0;
#endif
  if (!front) ng = -ng;
  // The shading sees the relief of a thread; the shadow, which offsets along the normal, the face as it is.
  vec4 relief = threadRelief(vWorld, ng, vThread);

  surfaceBase = m0.rgb;
  float metal = m0.a;
  float roughness = m1.x, dielectric = m1.y, clearcoat = m1.z, clearcoatRoughness = m1.w;
  float ior = m2.y, attenuationDistance = m2.z, subsurface = m2.w;
  vec3 attenuationColor = m3.rgb;
  float flakes = m3.a;
  int pattern = int(m4.x + 0.5);
  float scale = m4.y, strength = m4.z, anisotropy = m4.w;
  vec3 direction = m5.xyz;
  float layer = m5.w, toolDiameter = m6.x, dispersion = m6.y;
  N = relief.xyz;
  T = vec3(0.0);
  varianceAlong = 0.0;
  varianceAcross = 0.0;
  albedo = relief.w;
  float a2 = roughness * roughness * roughness * roughness;

#if defined(LOOK_GRAIN)
  if (pattern == PATTERN_GRAIN) grainPattern(vWorld, scale, strength, false, a2);
  if (pattern == PATTERN_STIPPLE) grainPattern(vWorld, scale, strength, true, a2);
  if (pattern == PATTERN_SLS) grainPattern(vWorld, scale, strength, true, a2);
#endif
#if defined(LOOK_BRUSHED)
  if (pattern == PATTERN_BRUSHED) brushedPattern(vWorld, direction, scale, strength);
#endif
#if defined(LOOK_LAYERS)
  // The sintered powder's layers are half as strong as its grain.
  if (pattern == PATTERN_FDM || pattern == PATTERN_SLA) layersPattern(vWorld, direction, layer, pattern, strength, a2);
  if (pattern == PATTERN_SLS) layersPattern(vWorld, direction, layer, pattern, 0.5 * strength, a2);
#endif
#if defined(LOOK_CARBON)
  if (pattern == PATTERN_CARBON) carbonPattern(vWorld, layer, strength);
#endif
#if defined(LOOK_MILLED)
  if (pattern == PATTERN_MILLED) milledPattern(vWorld, direction, toolDiameter, scale);
#endif
#if defined(LOOK_TURNED)
  if (pattern == PATTERN_TURNED) turnedPattern(vWorld, direction, scale);
#endif
#if defined(LOOK_MARBLE)
  if (pattern == PATTERN_MARBLE) marblePattern(vWorld, direction, scale);
#endif
#if defined(LOOK_WOOD)
  if (pattern == PATTERN_WOOD) woodPattern(vWorld, direction, scale, a2);
#endif

  // The roughness along and across the grooves; an isotropic surface has the same both ways.
  float alpha = sqrt(max(a2, MIN_ALPHA * MIN_ALPHA));
  float at = max(sqrt(alpha * alpha * (1.0 - anisotropy) * (1.0 - anisotropy) + varianceAlong), MIN_ALPHA);
  float ab = max(sqrt(alpha * alpha * (1.0 + anisotropy) * (1.0 + anisotropy) + varianceAcross), MIN_ALPHA);
  if (dot(T, T) < 0.5) {
    T = tangentAlong(N, vec3(1.0, 0.0, 0.0));
    float mean = sqrt(at * ab);
    at = mean;
    ab = mean;
  }
  T = normalize(T - N * dot(N, T));

  vec3 n = normalize(uViewRotation * N);
  vec3 t = normalize(uViewRotation * T);
  vec3 b = cross(n, t);
  vec3 ngv = normalize(uViewRotation * ng);
  if (dot(n, V) < MIN_FACING) n = normalize(n + V * (MIN_FACING - dot(n, V)));
  float NoV = max(dot(n, V), MIN_NOV);
  float prefilterRoughness = sqrt(0.5 * (at + ab));
#if defined(LOOK_ANISOTROPY)
  // Anisotropic reflections: the normal bent towards the grooves, so that the reflection streaks along them.
  float bend = (ab - at) / (ab + at);
  vec3 anisotropicNormal = cross(cross(t, V), t);
  const float MAX_BEND = 0.9;
  const float BEND_PER_ROUGHNESS = 4.0;
  vec3 bent = normalize(mix(n, anisotropicNormal, clamp(bend * clamp(BEND_PER_ROUGHNESS * prefilterRoughness, 0.0, 1.0),
    0.0, MAX_BEND)));
  vec3 R = reflect(-V, bent);
#else
  vec3 R = reflect(-V, n);
#endif
  float horizon = clamp(1.0 + HORIZON_FADE * dot(R, ngv), 0.0, 1.0);

  vec3 base = surfaceBase * albedo;
  vec3 f0 = mix(vec3(dielectric), base, metal);
#if defined(LOOK_FLAKES)
  // Metallic paint: bright aluminium flakes tinted by the paint.
  const float FLAKE_BRIGHTNESS = 2.4;
  const float FLAKE_FLOOR = 0.03;
  if (flakes > 0.0) f0 = mix(vec3(dielectric), min(base * FLAKE_BRIGHTNESS + FLAKE_FLOOR, vec3(1.0)), metal);
#endif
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
  vec3 irradiance = texture(uIrradiance, n).rgb * ao * uEnvironment;
  vec3 environment = reflection(R, prefilterRoughness);
  vec3 specular = FssEss * environment * horizon * horizon * specularOcclusion + Fms * (1.0 - Ess) * irradiance;
  vec3 kD = 1.0 - (FssEss + Fms * (1.0 - Ess));
  vec3 energy = 1.0 + f0 * (1.0 / max(Ess, MIN_ALBEDO) - 1.0);

  vec3 lightWorld = transpose(uViewRotation) * uKeyDirection;
  float shadow = keyShadow(vWorld, ng, lightWorld);
  float NoL = dot(n, uKeyDirection);
  // Light wraps around the terminator of a translucent material and comes out a little more saturated.
  float wrap = subsurface * WRAP_PER_SCATTERING;
  float wrapped = clamp((NoL + wrap) / (1.0 + wrap), 0.0, 1.0) / (1.0 + wrap);
  float peak = max(max(diffuse.r, diffuse.g), diffuse.b);
  vec3 saturated = sqrt(max(diffuse, SATURATION_FLOOR)) / max(sqrt(peak), MIN_PEAK);
  vec3 scatterTint = mix(vec3(1.0), saturated, subsurface * (1.0 - clamp(NoL * 2.0, 0.0, 1.0)));
  vec3 keyDiffuse = diffuse / PI * wrapped * scatterTint * uKeyColor * shadow;
  vec3 keyHighlight = keySpecular(n, t, b, at, ab, f0) * energy * uKeyColor * shadow
    * step(0.0, dot(ngv, uKeyDirection) + KEY_HORIZON);

  vec3 color = diffuse * kD * irradiance + specular + keyDiffuse + keyHighlight;

#if defined(LOOK_FLAKES)
  // Metallic paint: single flakes catching the key light sparkle at any distance, the room's light glitters finely.
  // The size of the flakes when the look names none, the least roughness of their lobe, the cone of half vectors that
  // catch the key light, the cells of directions of the half vector per light radius, the probability of a flake to
  // catch the room, the cells of directions of the normal for it, and the weight of the room's glitter.
  const float DEFAULT_FLAKE_SIZE = 0.03;
  const float MIN_FLAKE_ROUGHNESS = 0.05;
  const float FLAKE_CONE = 0.25;
  const float MIN_HALF_COSINE = 0.2;
  const float HALF_CELLS_PER_RADIUS = 2.0;
  const float ROOM_FLAKE_PROBABILITY = 0.04;
  const float ROOM_CELLS = 12.0;
  const float ROOM_GLITTER = 0.3;
  const float KEY_SEED = 1.0;
  const float ROOM_SEED = 2.0;
  if (flakes > 0.0) {
    float flakeSize = scale > 0.0 ? scale : DEFAULT_FLAKE_SIZE;
    vec3 Hk = normalize(V + uKeyDirection);
    float NoH = max(dot(n, Hk), 0.0);
    float af = max(sqrt(at * ab), MIN_FLAKE_ROUGHNESS);
    float probability = distributionGgx(NoH, af) * NoH * PI * uKeyRadius * uKeyRadius * FLAKE_CONE;
    vec2 halfDirection = vec2(dot(Hk, t), dot(Hk, b)) / max(NoH, MIN_HALF_COSINE);
    vec2 halfCell = floor(halfDirection * HALF_CELLS_PER_RADIUS / uKeyRadius);
    float keyGlints = glints(vWorld, flakeSize, probability, halfCell, KEY_SEED);
    float roomGlints = glints(vWorld, flakeSize, ROOM_FLAKE_PROBABILITY, floor(n.xy * ROOM_CELLS), ROOM_SEED);
    color += (keyHighlight * (keyGlints - 1.0)
      + FssEss * environment * specularOcclusion * (roomGlints - 1.0) * ROOM_GLITTER) * flakes;
  }
#endif

#if defined(LOOK_CLEARCOAT)
  // A clear coat over the look, by the face's own normal: its reflection of the room and of the key light.
  if (clearcoat > 0.0) {
    vec3 nc = ngv;
    float NoVc = max(dot(nc, V), MIN_NOV);
    float Fc = fresnelSchlick(vec3(CLEARCOAT_REFLECTANCE), NoVc).r * clearcoat;
    vec2 coatTable = texture(uReflectanceTable, vec2(NoVc, clearcoatRoughness)).rg;
    float coatAlpha = max(clearcoatRoughness * clearcoatRoughness, MIN_ALPHA);
    vec3 coatTangent = normalize(t - nc * dot(nc, t));
    vec3 coat = reflection(reflect(-V, nc), clearcoatRoughness) * (CLEARCOAT_REFLECTANCE * coatTable.x + coatTable.y)
      + keySpecular(nc, coatTangent, cross(nc, coatTangent), coatAlpha, coatAlpha, vec3(CLEARCOAT_REFLECTANCE))
        * uKeyColor * shadow;
    color = color * (1.0 - Fc) + coat * clearcoat;
  }
#endif

  vec3 encoded;
#if defined(LOOK_TRANSMISSION)
  if (glass) {
    // One glass surface over the image of what lies behind it: entering (it faces the eye) or leaving the glass
    // (totally reflecting beyond the critical angle), absorbing along the path to the next surface behind when entering.
    float back = texelFetch(uBackGlass, texel, 0).r;
    float thickness = back < 1.0 ? max(back - gl_FragCoord.z, 0.0) * uDepthRange : 0.0;
    vec3 reflectance = vec3(0.0), behind = vec3(0.0);
    float spread = dispersion > 0.0 ? dispersion : MIN_DISPERSION;
    for (int c = 0; c < 3; c++) {
      float index = ior + (float(c) - 1.0) * spread;
      vec3 ray = refract(-V, n, front ? 1.0 / index : index);
      if (dot(ray, ray) == 0.0) { reflectance[c] = 1.0; continue; }
      reflectance[c] = fresnelSchlick(vec3(dielectric), front ? NoV : abs(dot(ray, n))).r;
      float bendStrength = front ? (1.0 - 1.0 / index) * ENTER_BEND : (index - 1.0) * LEAVE_BEND;
      vec2 shift = ray.xy / max(abs(ray.z), MIN_RAY_COSINE) * min(thickness, uDepthRange * MAX_BEND_SHARE)
        * bendStrength / uViewSize;
      float blur = roughness > SMOOTH_GLASS ? roughness * BLUR_LEVELS + BLUR_OFFSET : 0.0;
      behind[c] = decodeSrgb(textureLod(uScene, screen + shift, blur).rgb)[c];
    }
    vec3 absorption = front && attenuationDistance > 0.0
      ? pow(max(attenuationColor, MIN_ATTENUATION_COLOR), vec3(thickness / attenuationDistance))
      : vec3(1.0);
    vec3 mirrored = front
      ? FssEss * environment * horizon + keyHighlight
      : reflectance * reflection(reflect(-V, n), max(prefilterRoughness, MIN_INNER_ROUGHNESS));
    vec3 through = behind * absorption * (1.0 - reflectance) + toneMapNeutral(mirrored * uExposure);
    if (front) through *= mix(1.0, GRAZING_DARKENING, smoothstep(GRAZING_START, GRAZING_END, NoV));
    encoded = encodeSrgb(through);
  } else {
    encoded = encodeSrgb(toneMapNeutral(color * (uExposure * shown)));
  }
#else
  encoded = encodeSrgb(toneMapNeutral(color * (uExposure * shown)));
#endif
  if (shown == 0.0) discard;
  int e = int(vEmphasis);
  float tint = e == 0 ? 0.0 : uTintWeight[e] + uTintGrazing * (1.0 - NoV) * (1.0 - NoV);
  outColor = vec4(mix(encoded, uTint[e], tint), 1.0);
}
`;
}

/**
 * The fragment shader of the shaded faces without the features of any look: the variant of every look until its own
 * is ready.
 */
export const SURFACE_FRAGMENT = surfaceFragment('');

/**
 * The fragment shader of the plain shading of the faces, on the vertices of `SURFACE_VERTEX`: the base colour of the
 * face's look lit by two lights fixed to the view, as the translucent triangles are, the tint of emphasis and the caps
 * of a section; faces of different bodies that lie on each other in stripes of both (see `FACE_OVERLAP`). The shading of
 * the basic rendering, and of the full one while its physically based shading is being compiled or the studio light is
 * not prefiltered yet. Short, so that it is compiled first and the model shows at once.
 */
export const PLAIN_FRAGMENT = `${HEADER}
${QUADRATIC_NORMAL}
${OUTPUT}
${TABLE_TEXEL}
${LOOK_TABLE}
${SURFACE_INPUTS}
${EMPHASIS_TINT}
${SECTION}
${SECTION_CAP}
${SURFACE_DEPTH}
${FACE_OVERLAP}
uniform mat3 uViewRotation;
out vec4 outColor;
// The light upper left in front, a weaker fill lower right, and the ambient light, as for translucent triangles.
const vec3 MAIN_LIGHT = vec3(-0.35, 0.55, 0.75);
const vec3 FILL_LIGHT = vec3(0.6, -0.2, 0.5);
const float AMBIENT = 0.35;
const float MAIN_STRENGTH = 0.55;
const float FILL_STRENGTH = 0.2;
void main() {
  if (cutAway(vWorld) || hiddenInterior(vFlags)) discard;
  if (isCap(vFlags)) {
    outColor = vec4(uCapColor, 1.0);
    return;
  }
  vec3 world = normalize(quadraticNormal(vNormal, vSide0, vSide1, vSide2, vBarycentric));
  // Hidden fragments are discarded at the end, after everything that takes derivatives.
  float shown = overlapShare(surfaceDepth(vWorld, world, vSag, vBarycentric), bodyNumber(vFlags));
  vec3 n = normalize(uViewRotation * world);
  if (!gl_FrontFacing) n = -n;
  float lit = AMBIENT + MAIN_STRENGTH * max(dot(n, normalize(MAIN_LIGHT)), 0.0)
    + FILL_STRENGTH * max(dot(n, normalize(FILL_LIGHT)), 0.0);
  vec3 encoded = encodeSrgb(lookTexel(vLook, 0).rgb * lit * shown);
  if (shown == 0.0) discard;
  int e = int(vEmphasis);
  outColor = vec4(mix(encoded, uTint[e], e == 0 ? 0.0 : uTintWeight[e]), 1.0);
}
`;

/**
 * What a pass of the depth of the faces draws (`uSelect` of `FACE_DEPTH_FRAGMENT`): every face that is kept; what the
 * opaque pass draws (every face but glass, the caps included); every face whose look transmits light, its caps
 * included; the caps alone.
 */
export const DEPTH_SELECT_ALL = 0;
export const DEPTH_SELECT_OPAQUE = 1;
export const DEPTH_SELECT_GLASS = 2;
export const DEPTH_SELECT_CAPS = 3;

/**
 * The fragment shader of the depth of faces, on the vertices of `SURFACE_VERTEX` (invariant, so that its depths are
 * those of the shading): the faces `uSelect` names, with `uBehindNearGlass` only those behind the nearest glass. Glass
 * is told from the opaque faces only with `uGlassShown` (see `GLASS_SELECTION`), else every face counts as opaque.
 */
export const FACE_DEPTH_FRAGMENT = `${HEADER}
${TABLE_TEXEL}
${LOOK_TABLE}
${SURFACE_INPUTS}
${SECTION}
${SECTION_CAP}
${GLASS_SELECTION}
const int SELECT_OPAQUE = ${DEPTH_SELECT_OPAQUE};
const int SELECT_GLASS = ${DEPTH_SELECT_GLASS};
const int SELECT_CAPS = ${DEPTH_SELECT_CAPS};
uniform int uSelect;
uniform bool uGlassShown;
uniform bool uBehindNearGlass;
void main() {
  float depthChange = depthStep();
  float slack = glassSlack(depthChange);
  if (cutAway(vWorld)) discard;
  if (uSelect != SELECT_GLASS && !uGlassShown && hiddenInterior(vFlags)) discard;
  bool glass = uGlassShown && drawnAsGlass(vLook, vFlags, depthChange);
  if (uSelect == SELECT_OPAQUE && glass) discard;
  if (uSelect == SELECT_GLASS && !transmitsLight(vLook)) discard;
  if (uSelect == SELECT_CAPS && (glass || !isCap(vFlags))) discard;
  if (uBehindNearGlass && gl_FragCoord.z <= nearGlassDepth() + slack) discard;
}
`;

/**
 * The fragment shader of the depth of the section's plane, on the vertices of `FULLSCREEN_VERTEX`: the window depth of
 * the plane `uPlane` (a, b, c, d with a x + b y + c z + d = 0 in normalized device coordinates, c not zero) at the
 * pixel, so that the caps lie at the plane and hide what lies behind it.
 */
export const SECTION_DEPTH_FRAGMENT = `${HEADER}
uniform vec4 uPlane;
uniform vec2 uViewport;
void main() {
  vec2 device = gl_FragCoord.xy / uViewport * 2.0 - 1.0;
  float z = -(dot(uPlane.xy, device) + uPlane.w) / uPlane.z;
  gl_FragDepth = clamp(0.5 * z + 0.5, 0.0, 1.0);
}
`;

/** The vertex shader of the depth-only passes (the shadow map): positions only. */
export const DEPTH_VERTEX = `${HEADER}
${ATTRIBUTES}
${PLACEMENT}
uniform mat4 uViewProjection;
out vec3 vWorld;
void main() {
  vWorld = placed(aPosition);
  gl_Position = uViewProjection * vec4(vWorld, 1.0);
}
`;

/** The fragment shader of the depth-only passes: what a section cuts away casts no shadow. */
export const DEPTH_FRAGMENT = `${HEADER}
${SECTION}
in vec3 vWorld;
void main() {
  if (cutAway(vWorld)) discard;
}
`;

/** The vertex shader of plainly lit translucent triangles (those of debug values): normal data in view space. */
export const TRANSLUCENT_VERTEX = `${HEADER}
${ATTRIBUTES}
${PLACEMENT}
uniform mat4 uViewProjection;
uniform mat4 uView;
out vec3 vWorld;
out vec3 vNormal;
out vec3 vBarycentric;
flat out vec3 vSide0;
flat out vec3 vSide1;
flat out vec3 vSide2;
void main() {
  int corner = gl_VertexID % 3;
  vBarycentric = vec3(corner == 0, corner == 1, corner == 2);
  vWorld = placed(aPosition);
  mat3 rotation = mat3(uView);
  vNormal = rotation * turned(aNormal);
  vSide0 = rotation * turned(aSide0.xyz);
  vSide1 = rotation * turned(aSide1.xyz);
  vSide2 = rotation * turned(aSide2.xyz);
  gl_Position = uViewProjection * vec4(vWorld, 1.0);
}
`;

/**
 * The fragment shader of plainly lit translucent triangles: a flat colour lit by two lights fixed to the view and a
 * little from above, with a soft highlight, at the given opacity.
 */
export const TRANSLUCENT_FRAGMENT = `${HEADER}
${QUADRATIC_NORMAL}
${SECTION}
in vec3 vWorld;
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
  if (cutAway(vWorld)) discard;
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
${PLACEMENT}
${PLACED_STATE}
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
  vWorld = placed(aPosition);
  vNormal = turned(aNormal);
  vSide0 = turned(aSide0.xyz);
  vSide1 = turned(aSide1.xyz);
  vSide2 = turned(aSide2.xyz);
  vThread = slotThread(placedState(aSlot));
  gl_Position = uViewProjection * vec4(vWorld, 1.0);
}
`;

/**
 * The fragment shader of a ghost, on the vertices of `GHOST_VERTEX`: a colour lit softly from the view, more
 * opaque towards the silhouette like a glass, with a soft highlight. It does not depend on what lies behind the ghost,
 * so that it has no line where it passes through the model.
 */
export const GHOST_FRAGMENT = `${HEADER}
${QUADRATIC_NORMAL}
${TABLE_TEXEL}
${THREAD_RELIEF}
${SECTION}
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
  if (cutAway(vWorld)) discard;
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
${PLACEMENT}
uniform mat4 uViewProjection;
uniform mat4 uView;
out vec3 vWorld;
out vec3 vNormal;
void main() {
  vWorld = placed(aPosition);
  vNormal = mat3(uView) * turned(aNormal);
  gl_Position = uViewProjection * vec4(vWorld, 1.0);
}
`;

/** The fragment shader of the view-space normals, encoded into [0, 1]. */
export const NORMAL_FRAGMENT = `${HEADER}
${SECTION}
in vec3 vWorld;
in vec3 vNormal;
out vec4 outColor;
void main() {
  if (cutAway(vWorld)) discard;
  vec3 n = normalize(vNormal);
  if (!gl_FrontFacing) n = -n;
  outColor = vec4(n * 0.5 + 0.5, 1.0);
}
`;
