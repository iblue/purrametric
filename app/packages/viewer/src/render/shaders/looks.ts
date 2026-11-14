// GLSL of the looks: the lookup of a look's record in the look table, the noise the patterns are made of, the surface
// patterns (grain, brushing, the layers of prints, carbon weave, milling, turning, marble, wood) and the glints of
// metallic flakes. Each pattern is compiled only into the variants of the shading whose looks need it (see
// `LookFeature`): a pattern's function is guarded by the define of its feature.
import type { LookFeature } from '../looks';
import { LOOK_TEXELS, PATTERN_NUMBERS } from '../looks';

/** The define that compiles a feature into a variant of the shading. */
export function featureDefine(feature: LookFeature): string {
  return `LOOK_${feature.toUpperCase()}`;
}

/** The defines of a variant key (see `featureKey`), one line each, to follow the version line of a shader. */
export function featureDefines(key: string): string {
  return key
    .split(',')
    .filter((feature) => feature !== '')
    .map((feature) => `#define LOOK_${feature.toUpperCase()}\n`)
    .join('');
}

/**
 * The texel `i` of the record of look `look` in the look table (see `packLook` for what each texel holds).
 *
 * # Preconditions
 * The shader includes `TABLE_TEXEL` before.
 */
export const LOOK_TABLE = `
uniform sampler2D uLooks;
const int LOOK_TEXELS = ${LOOK_TEXELS};
vec4 lookTexel(uint look, int i) {
  return tableTexel(uLooks, int(look) * LOOK_TEXELS + i);
}
`;

/** The numbers of the patterns as the shading compares them. */
const PATTERN_CONSTANTS = Object.entries(PATTERN_NUMBERS)
  .map(([name, number]) => `const int PATTERN_${name.toUpperCase()} = ${number};`)
  .join('\n');

/**
 * Noise for the patterns: a hash of the integer lattice (a three-round PCG), gradient noise with its analytic gradient
 * (quintic interpolation), and a fractal sum of it.
 */
export const LOOK_NOISE = `
${PATTERN_CONSTANTS}
// The multiplier and increment of the linear congruential step of PCG, and the shift of its xor step.
const uint PCG_MULTIPLIER = 1664525u;
const uint PCG_INCREMENT = 1013904223u;
const uint PCG_SHIFT = 16u;
// 2³², the number of values of a uint, which maps a hash onto [0, 1).
const float UINT_RANGE = 4294967296.0;
uvec3 pcg3(uvec3 v) {
  v = v * PCG_MULTIPLIER + PCG_INCREMENT;
  v.x += v.y * v.z; v.y += v.z * v.x; v.z += v.x * v.y;
  v ^= v >> PCG_SHIFT;
  v.x += v.y * v.z; v.y += v.z * v.x; v.z += v.x * v.y;
  return v;
}
// Three values in [0, 1) for a lattice cell.
vec3 random3(vec3 cell) { return vec3(pcg3(uvec3(ivec3(cell)))) / UINT_RANGE; }
// A random gradient of a lattice point, in [-1, 1)³.
vec3 latticeGradient(vec3 cell) { return random3(cell) * 2.0 - 1.0; }
// Gradient noise at x and its gradient: (value, d/dx, d/dy, d/dz). The weights are the quintic 6t⁵ − 15t⁴ + 10t³, whose
// first and second derivatives vanish at the lattice, and its derivative 30t²(t − 1)².
// Adapted from the function noised by Inigo Quilez (https://iquilezles.org/articles/gradientnoise/), MIT License.
vec4 noiseWithGradient(vec3 x) {
  vec3 i = floor(x), f = x - i;
  vec3 u = f * f * f * (f * (f * 6.0 - 15.0) + 10.0);
  vec3 du = 30.0 * f * f * (f * (f - 2.0) + 1.0);
  vec3 ga = latticeGradient(i), gb = latticeGradient(i + vec3(1, 0, 0));
  vec3 gc = latticeGradient(i + vec3(0, 1, 0)), gd = latticeGradient(i + vec3(1, 1, 0));
  vec3 ge = latticeGradient(i + vec3(0, 0, 1)), gf = latticeGradient(i + vec3(1, 0, 1));
  vec3 gg = latticeGradient(i + vec3(0, 1, 1)), gh = latticeGradient(i + vec3(1, 1, 1));
  float va = dot(ga, f), vb = dot(gb, f - vec3(1, 0, 0)), vc = dot(gc, f - vec3(0, 1, 0));
  float vd = dot(gd, f - vec3(1, 1, 0)), ve = dot(ge, f - vec3(0, 0, 1)), vf = dot(gf, f - vec3(1, 0, 1));
  float vg = dot(gg, f - vec3(0, 1, 1)), vh = dot(gh, f - vec3(1, 1, 1));
  float k1 = vb - va, k2 = vc - va, k3 = ve - va, k4 = va - vb - vc + vd;
  float k5 = va - vc - ve + vg, k6 = va - vb - ve + vf, k7 = -va + vb + vc - vd + ve - vf - vg + vh;
  vec3 g1 = gb - ga, g2 = gc - ga, g3 = ge - ga, g4 = ga - gb - gc + gd;
  vec3 g5 = ga - gc - ge + gg, g6 = ga - gb - ge + gf, g7 = -ga + gb + gc - gd + ge - gf - gg + gh;
  float v = va + k1 * u.x + k2 * u.y + k3 * u.z + k4 * u.x * u.y + k5 * u.y * u.z + k6 * u.z * u.x
    + k7 * u.x * u.y * u.z;
  vec3 d = ga + g1 * u.x + g2 * u.y + g3 * u.z + g4 * u.x * u.y + g5 * u.y * u.z + g6 * u.z * u.x
    + g7 * u.x * u.y * u.z
    + du * (vec3(k1, k2, k3) + u.yzx * vec3(k4, k5, k6) + u.zxy * vec3(k6, k4, k5) + k7 * u.yzx * u.zxy);
  return vec4(v, d);
}
// A fractal sum of octaves of the noise, each twice as fine and half as strong, with its gradient.
const int FRACTAL_MAX_OCTAVES = 5;
// The step of frequency between octaves: a little off 2, so that the lattices of the octaves do not line up.
const float FRACTAL_LACUNARITY = 2.03;
// The offset of each octave in the lattice, so that the octaves are not correlated.
const float FRACTAL_OCTAVE_SHIFT = 17.13;
vec4 fractalNoise(vec3 p, int octaves) {
  vec4 sum = vec4(0.0);
  float amplitude = 0.5, frequency = 1.0;
  for (int i = 0; i < FRACTAL_MAX_OCTAVES; i++) {
    if (i >= octaves) break;
    vec4 n = noiseWithGradient(p * frequency + float(i) * FRACTAL_OCTAVE_SHIFT);
    sum += amplitude * vec4(n.x, n.yzw * frequency);
    frequency *= FRACTAL_LACUNARITY;
    amplitude *= 0.5;
  }
  return sum;
}
`;

/**
 * The surface patterns. They work on the state of the surface at the fragment, set up by the shading before them: the
 * shading normal `N` (world), the direction of grooves `T` for anisotropic reflections (zero for none), the slope
 * variances added along and across it (`varianceAlong`, `varianceAcross`: structure finer than a pixel, filtered into
 * roughness), a factor on the albedo, the base colour, the squared GGX roughness squared (`a2`), the footprint of the
 * pixel on the surface and the change of the position from one pixel to the next.
 *
 * Every pattern fades into its filtered average where the pixel covers more than a share of its structure, so that it
 * never flickers: its relief moves into roughness as the view zooms out.
 */
export const LOOK_PATTERNS = `
vec3 N;
vec3 T;
float varianceAlong;
float varianceAcross;
float albedo;
vec3 surfaceBase;
float footprint;
vec3 pixelStepX;
vec3 pixelStepY;
uniform vec3 uModelCenter;
uniform vec3 uModelHalfExtent;

// A structure of a size fades into its average where the pixel covers between these shares of it.
const float FADE_FOOTPRINT_START = 0.22;
const float FADE_FOOTPRINT_END = 0.6;
float fadeBySize(float size) { return smoothstep(FADE_FOOTPRINT_START, FADE_FOOTPRINT_END, footprint / size); }
// The periods per pixel of the phase dot(p, g), for g the direction over the period.
float periodsPerPixel(vec3 g) { return abs(dot(pixelStepX, g)) + abs(dot(pixelStepY, g)); }
// A periodic structure fades into its average between these periods per pixel.
const float FADE_RATE_START = 0.3;
const float FADE_RATE_END = 0.75;
float fadeByRate(float rate) { return smoothstep(FADE_RATE_START, FADE_RATE_END, rate); }
// A unit vector across a direction, from the world axis least parallel to it.
const float AXIS_POLE = 0.9;
vec3 acrossAxis(vec3 a) {
  return normalize(cross(a, abs(a.x) < AXIS_POLE ? vec3(1.0, 0.0, 0.0) : vec3(0.0, 1.0, 0.0)));
}
// Shorter vectors have no direction of their own.
const float MIN_LENGTH = 1e-4;
// The normal tilted by a gradient of height.
vec3 bump(vec3 n, vec3 g) { return normalize(n - (g - n * dot(n, g))); }
// The direction d laid into the surface; across the normal if d nearly is the normal.
const float TANGENT_MIN_SQUARED = 0.04;
vec3 tangentAlong(vec3 n, vec3 d) {
  vec3 t = d - n * dot(n, d);
  if (dot(t, t) < TANGENT_MIN_SQUARED) t = cross(n, abs(n.x) < AXIS_POLE ? vec3(1.0, 0.0, 0.0) : vec3(0.0, 1.0, 0.0));
  return normalize(t);
}

#if defined(LOOK_GRAIN)
// A grain (blasting, casting, a moulded stipple): two octaves of noise tilt the normal. Zoomed out, its slopes are the
// look's roughness; zoomed in, they become visible bumps and the roughness that remains is less.
// The variance of the slopes per unit of strength, the share of the roughness it may take, the tilt per unit of
// strength, the scale and offset of the finer octave and its weight.
const float GRAIN_VARIANCE = 0.06;
const float GRAIN_MAX_SHARE = 0.85;
const float GRAIN_TILT = 0.35;
const float GRAIN_FINE_SCALE = 0.45;
const float GRAIN_FINE_OFFSET = 11.3;
const float GRAIN_FINE_WEIGHT = 0.5;
void grainPattern(vec3 p, float scale, float strength, bool billowed, inout float a2) {
  float fade = fadeBySize(scale);
  float variance = min(GRAIN_VARIANCE * strength * strength, a2 * GRAIN_MAX_SHARE);
  a2 -= variance * (1.0 - fade);
  if (fade >= 1.0) return;
  vec4 coarse = noiseWithGradient(p / scale);
  vec4 fine = noiseWithGradient(p / (scale * GRAIN_FINE_SCALE) + GRAIN_FINE_OFFSET);
  // Billowed (a stipple): the absolute value of the noise, round dimples instead of a soft grain.
  vec3 g = billowed
    ? sign(coarse.x) * coarse.yzw + GRAIN_FINE_WEIGHT * sign(fine.x) * fine.yzw
    : coarse.yzw + GRAIN_FINE_WEIGHT * fine.yzw;
  N = bump(N, g * strength * GRAIN_TILT * (1.0 - fade));
}
#endif

#if defined(LOOK_BRUSHED)
// Brushing along d: noise squeezed along the strokes into streaks.
// How much longer the streaks are than wide, the scale, offset and weight of the second octave, and the tilt.
const float BRUSH_STRETCH = 60.0;
const float BRUSH_FINE_SCALE = 2.7;
const float BRUSH_FINE_OFFSET = 5.1;
const float BRUSH_FINE_WEIGHT = 0.6;
const float BRUSH_TILT = 0.3;
void brushedPattern(vec3 p, vec3 d, float scale, float strength) {
  T = tangentAlong(N, d);
  float fade = fadeBySize(scale);
  if (fade >= 1.0) return;
  vec3 q = p / scale;
  float along = dot(q, d);
  vec3 squeezed = q + d * (along / BRUSH_STRETCH - along);
  vec4 coarse = noiseWithGradient(squeezed);
  vec4 fine = noiseWithGradient(squeezed * BRUSH_FINE_SCALE + BRUSH_FINE_OFFSET);
  vec3 g = coarse.yzw + BRUSH_FINE_WEIGHT * fine.yzw;
  g = g + d * (dot(d, g) * (1.0 / BRUSH_STRETCH - 1.0));
  N = bump(N, g * strength * BRUSH_TILT * (1.0 - fade));
}
#endif

#if defined(LOOK_LAYERS)
// The layers of a print: the wall is a stack of layers of height h along the build direction b. Per period the
// surface shows the rounded outer bead of a layer (fused filament; a flat riser for resin and powder) and the flat top
// of the layer, each in the share of its projected length.
// The 8 sample points within a pixel (n-rooks), over which the layers are averaged where a period spans few pixels.
const int LAYER_SAMPLES = 8;
const vec2 PIXEL_SAMPLES[LAYER_SAMPLES] = vec2[LAYER_SAMPLES](
  vec2(-0.4375, -0.3125), vec2(-0.3125, 0.3125), vec2(-0.1875, -0.0625), vec2(-0.0625, 0.4375),
  vec2(0.0625, -0.4375), vec2(0.1875, 0.0625), vec2(0.3125, -0.1875), vec2(0.4375, 0.1875));
// Seeds of the random values of a layer.
const float LAYER_SEED_ROW = 17.0;
const float LAYER_SEED_KIND = 5.0;
// How much the albedo of a layer varies: more for filament (the extrusion varies) than for resin and powder.
const float FILAMENT_ALBEDO_SPREAD = 0.07;
const float RESIN_ALBEDO_SPREAD = 0.03;
// How much a layer's phase wanders, as a share of a layer.
const float LAYER_PHASE_SPREAD = 0.08;
// The wander of the extrusion along a layer: its frequency along the wall, its frequency over the layers, its seed and
// its amplitude as a share of a layer.
const float EXTRUSION_WANDER_FREQUENCY = 1.3;
const float EXTRUSION_WANDER_LAYERS = 0.71;
const float EXTRUSION_WANDER_SEED = 3.1;
const float EXTRUSION_WANDER = 0.06;
// The guard of an angle against a vertical wall in the division by its cosine.
const float MIN_COSINE = 1e-3;
// The bead's profile: how much flatter than a circle it is (the tangent of its slope is scaled), and the largest
// slope angle (just under a right angle).
const float BEAD_FLATTENING = 0.6;
const float BEAD_MAX_ANGLE = 1.55;
// The crevice between beads sees less of the room: the darkening, from which share of the bead's slope on.
const float CREVICE_DARKENING = 0.22;
const float CREVICE_START = 0.6;
const float BEAD_SLOPE = 0.99;
// The top skin of a layer: extrusion lines at ±45°, alternating per layer, their pitch in millimetres, their random
// shift, and the sag of a line over an overhang and on a top.
const float LINE_PITCH = 0.45;
const float LINE_SHIFT = 0.3;
const float OVERHANG_SAG = 0.45;
const float TOP_SAG = 0.14;
// The guard of the alternation of the skin's direction against rounding at the boundary of a layer.
const float LAYER_ROUNDING = 0.013;
// The flatness of the lines' profile: their slope grows like 1 / sqrt(1 − k x²).
const float LINE_PROFILE = 0.85;
// The fine ridge on the risers of resin and powder prints, its height, and the width of the softened corner between
// riser and tread.
const float RISER_RIDGE = 0.12;
const float STEP_CORNER = 0.08;
vec4 layerMicro(vec3 p, vec3 b, float h, int kind, float up, vec3 bb, vec3 nh, float ca, float sa, float fadeLines) {
  float s = dot(p, b) / h;
  float index = floor(s);
  vec3 r = random3(vec3(index, LAYER_SEED_ROW, LAYER_SEED_KIND + float(kind)));
  float albedoFactor = 1.0 + (r.x - 0.5) * (kind == PATTERN_FDM ? FILAMENT_ALBEDO_SPREAD : RESIN_ALBEDO_SPREAD);
  float u = fract(s + (r.y - 0.5) * LAYER_PHASE_SPREAD);
  if (up < 0.0) u = 1.0 - u;
  vec3 m;
  if (kind == PATTERN_FDM) {
    float wander = noiseWithGradient(vec3(dot(p, cross(b, nh + vec3(MIN_COSINE))) * EXTRUSION_WANDER_FREQUENCY,
      index * EXTRUSION_WANDER_LAYERS, EXTRUSION_WANDER_SEED)).x;
    u = fract(u + wander * EXTRUSION_WANDER * ca);
    float beadShare = 0.5 * ca * (1.0 + ca);
    if (u < beadShare) {
      float elevation = asin(sa);
      float phi = elevation + asin(clamp(2.0 * u / max(ca, MIN_COSINE) - 1.0, -1.0, 1.0));
      phi = atan(BEAD_FLATTENING * tan(clamp(phi, -BEAD_MAX_ANGLE, BEAD_MAX_ANGLE)));
      m = cos(phi) * nh + sin(phi) * bb;
      albedoFactor *= 1.0 - CREVICE_DARKENING * smoothstep(CREVICE_START, 1.0, abs(phi) / BEAD_SLOPE);
    } else {
      vec3 e1 = acrossAxis(b), e2 = cross(b, e1);
      vec3 line = normalize(mod(floor(s + LAYER_ROUNDING), 2.0) < 0.5 ? e1 + e2 : e1 - e2);
      float x = fract(dot(p, line) / LINE_PITCH + r.z * LINE_SHIFT) * 2.0 - 1.0;
      float sag = up < 0.0 ? OVERHANG_SAG : TOP_SAG;
      m = normalize(bb + line * (sag * x / sqrt(1.0 - LINE_PROFILE * x * x)) * (1.0 - fadeLines));
    }
  } else {
    float riserShare = ca * ca;
    m = u < riserShare ? normalize(nh + bb * RISER_RIDGE * sin(2.0 * PI * u / max(riserShare, MIN_COSINE))) : bb;
    float corner = smoothstep(0.0, STEP_CORNER, abs(u - riserShare)) * smoothstep(0.0, STEP_CORNER, min(u, 1.0 - u));
    m = normalize(mix(normalize(nh + bb), m, corner));
  }
  return vec4(m, albedoFactor);
}
// The bed's face of a print: where the normal points down the build direction by more than this cosine, within this
// share of a layer of the lowest point of the part, it is a smooth copy of the build plate, its roughness scaled.
const float BED_COSINE = 0.985;
const float BED_REACH = 0.6;
const float BED_ROUGHNESS_SCALE = 0.09;
// The variance of the layers' slopes across them where they are finer than a pixel, for filament and for resin.
const float FILAMENT_LAYER_VARIANCE = 0.3;
const float RESIN_LAYER_VARIANCE = 0.08;
// Below this cosine of the elevation, a wall is too steep for the layers to have a direction along it.
const float LAYER_TANGENT_MIN = 0.05;
// Tops of filament prints: the elevation above which the skin's lines show, and their variance.
const float TOP_COSINE = 0.9;
const float TOP_LINE_VARIANCE = 0.01;
// Overhangs of filament prints are rougher, up to this factor where the bead does not cover them.
const float OVERHANG_ROUGHENING = 3.3;
// Above this many periods per pixel, the layers are averaged over the samples of the pixel.
const float SUPERSAMPLE_RATE = 0.06;
// The spread of the normals within a pixel becomes roughness (Toksvig): its weight, and the least mean length.
const float TOKSVIG_WEIGHT = 0.5;
const float TOKSVIG_MIN_LENGTH = 0.05;
void layersPattern(vec3 p, vec3 b, float h, int kind, float strength, inout float a2) {
  float nb = dot(N, b);
  float up = nb >= 0.0 ? 1.0 : -1.0;
  vec3 bb = b * up;
  vec3 nh = N - b * nb;
  float ca = length(nh), sa = abs(nb);
  nh = ca > MIN_LENGTH ? nh / ca : vec3(0.0);
  float plate = dot(uModelCenter, b) - dot(uModelHalfExtent, abs(b));
  if (nb < -BED_COSINE && dot(p, b) - plate < BED_REACH * h) { a2 *= BED_ROUGHNESS_SCALE; return; }
  vec3 e1 = acrossAxis(b), e2 = cross(b, e1);
  float rate = periodsPerPixel(b / h);
  float lineRate = max(periodsPerPixel((e1 + e2) * (sqrt(0.5) / LINE_PITCH)),
    periodsPerPixel((e1 - e2) * (sqrt(0.5) / LINE_PITCH)));
  float fade = fadeByRate(rate), fadeLines = fadeByRate(lineRate);
  float beadShare = kind == PATTERN_FDM ? 0.5 * ca * (1.0 + ca) : ca * ca;
  if (ca > LAYER_TANGENT_MIN) T = normalize(cross(b, N));
  varianceAcross += fade * (kind == PATTERN_FDM ? FILAMENT_LAYER_VARIANCE : RESIN_LAYER_VARIANCE) * ca * ca * strength;
  if (kind == PATTERN_FDM && sa > TOP_COSINE) {
    vec3 line = normalize(mod(floor(dot(p, b) / h + LAYER_ROUNDING), 2.0) < 0.5 ? e1 + e2 : e1 - e2);
    T = normalize(cross(bb, line));
    varianceAcross += fadeLines * TOP_LINE_VARIANCE * (1.0 - beadShare);
  }
  if (kind == PATTERN_FDM && up < 0.0) a2 = min(1.0, a2 * mix(1.0, OVERHANG_ROUGHENING, 1.0 - beadShare));
  if (fade >= 1.0 && (kind != PATTERN_FDM || fadeLines >= 1.0 || beadShare >= 1.0)) return;
  int samples = max(rate, lineRate) > SUPERSAMPLE_RATE ? LAYER_SAMPLES : 1;
  vec3 sum = vec3(0.0);
  float albedoSum = 0.0;
  for (int i = 0; i < LAYER_SAMPLES; i++) {
    if (i >= samples) break;
    vec2 o = samples == 1 ? vec2(0.0) : PIXEL_SAMPLES[i];
    vec4 micro = layerMicro(p + pixelStepX * o.x + pixelStepY * o.y, b, h, kind, up, bb, nh, ca, sa, fadeLines);
    sum += micro.xyz;
    albedoSum += micro.w;
  }
  sum /= float(samples);
  float len = length(sum);
  a2 = min(1.0, a2 + (1.0 - len) / max(len, TOKSVIG_MIN_LENGTH) * TOKSVIG_WEIGHT * strength * (1.0 - fade));
  albedo *= mix(albedoSum / float(samples), 1.0, fade);
  N = normalize(mix(N, sum / max(len, MIN_LENGTH), strength * (1.0 - fade)));
}
#endif

#if defined(LOOK_CARBON)
// A 2×2 twill of carbon tows of width w, box-mapped on the dominant axis of the normal.
// The variance across the fibres, the slope of a tow across and along it, the width of the gaps between tows across
// and along, their darkness, the seeds of warp and weft, and how much the tows' brightness varies.
const float CARBON_VARIANCE = 0.12;
const float TOW_SLOPE_ACROSS = 0.55;
const float TOW_SLOPE_ALONG = 0.4;
const float TOW_GAP_ACROSS = 0.14;
const float TOW_GAP_ALONG = 0.06;
const float TOW_GAP_DARKNESS = 0.35;
const float WARP_SEED = 3.0;
const float WEFT_SEED = 4.0;
const float TOW_BRIGHTNESS_MIN = 0.85;
const float TOW_BRIGHTNESS_SPREAD = 0.3;
// Zoomed out, the weave keeps this share of its contrast.
const float WEAVE_FADED_CONTRAST = 0.6;
// The period of the twill in tows.
const float TWILL_PERIOD = 4.0;
void carbonPattern(vec3 p, float tow, float strength) {
  vec3 an = abs(N);
  vec3 U, V2;
  if (an.x >= an.y && an.x >= an.z) { U = vec3(0.0, 0.0, 1.0); V2 = vec3(0.0, 1.0, 0.0); }
  else if (an.y >= an.z) { U = vec3(1.0, 0.0, 0.0); V2 = vec3(0.0, 0.0, 1.0); }
  else { U = vec3(1.0, 0.0, 0.0); V2 = vec3(0.0, 1.0, 0.0); }
  vec2 uv = vec2(dot(p, U), dot(p, V2)) / tow;
  vec2 c = floor(uv), f = uv - c;
  float k = mod(c.x + c.y, TWILL_PERIOD);
  bool warp = k < 2.0;
  float along = warp ? (k + f.x) * 0.5 : (k - 2.0 + f.y) * 0.5;
  float across = warp ? f.y : f.x;
  vec3 fibre = warp ? U : V2, acrossFibre = warp ? V2 : U;
  float xa = across * 2.0 - 1.0, ya = along * 2.0 - 1.0;
  float fade = fadeBySize(tow * 0.5);
  T = tangentAlong(N, fibre);
  varianceAcross += CARBON_VARIANCE;
  vec3 g = acrossFibre * (TOW_SLOPE_ACROSS * xa) + fibre * (TOW_SLOPE_ALONG * ya * ya * ya);
  N = bump(N, g * strength * (1.0 - fade));
  float gap = smoothstep(0.0, TOW_GAP_ACROSS, 1.0 - abs(xa)) * smoothstep(0.0, TOW_GAP_ALONG, 1.0 - abs(ya));
  vec3 r = random3(vec3(c, warp ? WARP_SEED : WEFT_SEED));
  float tone = mix(TOW_GAP_DARKNESS, 1.0, gap) * (TOW_BRIGHTNESS_MIN + TOW_BRIGHTNESS_SPREAD * r.x);
  albedo *= mix(1.0, tone, 1.0 - fade * WEAVE_FADED_CONTRAST);
}
#endif

#if defined(LOOK_MILLED)
// Milling with the tool along a: floors (faces across the tool) show the passes of a face mill (arcs of the tool's
// radius, zig-zag, the last pass over a point wins), walls (along the tool) the flute marks and the steps of the depth
// of cut, other faces the scallops of a ball end mill.
// Floors are faces whose normal is within this cosine of the tool, walls those below the other.
const float FLOOR_COSINE = 0.96;
const float WALL_COSINE = 0.2;
// The step-over of the passes as a share of the diameter, the seed of a pass's phase and its spread.
const float STEP_OVER = 0.62;
const float PASS_SEED = 3.0;
const float PASS_PHASE_SPREAD = 10.0;
const float MIN_ARC = 1e-4;
// The tilt of the feed marks, their variance zoomed out.
const float FEED_TILT = 0.1;
const float FEED_VARIANCE = 0.012;
// The rim of each pass: its darkening and its width as a share of the diameter; the tilted spindle cuts one side of a
// pass a little brighter.
const float PASS_RIM_DARKENING = 0.14;
const float PASS_RIM_WIDTH = 0.015;
const float SPINDLE_TILT_BRIGHTNESS = 0.035;
// Walls: the flute marks are a brushing at this share of the feed and strength; the steps of the depth of cut lie at
// this share of the diameter, darkened by this much, sharp over a few hundredths of a millimetre.
const float FLUTE_SCALE = 0.7;
const float FLUTE_STRENGTH = 0.3;
const float DEPTH_STEP = 0.3;
const float DEPTH_STEP_DARKENING = 0.12;
const float DEPTH_STEP_MIN_WIDTH = 0.004;
// Other faces: the scallops of the ball end mill, their step in millimetres, tilt and variance.
const float SCALLOP_STEP = 0.3;
const float SCALLOP_TILT = 0.3;
const float SCALLOP_VARIANCE = 0.03;
const float ACROSS_GUARD = 1e-5;
void milledPattern(vec3 p, vec3 a, float diameter, float feed) {
  float na = abs(dot(N, a));
  vec3 e1 = acrossAxis(a), e2 = cross(a, e1);
  if (na > FLOOR_COSINE) {
    float radius = 0.5 * diameter, step = STEP_OVER * diameter;
    float u = dot(p, e1), v = dot(p, e2);
    float pass = floor((v + radius) / step);
    float dv = clamp(v - pass * step, -radius, radius);
    float direction = mod(pass, 2.0) < 0.5 ? 1.0 : -1.0;
    float w = sqrt(max(radius * radius - dv * dv, MIN_ARC));
    float phase = (direction * u + w) / feed + random3(vec3(pass, PASS_SEED, PASS_SEED)).x * PASS_PHASE_SPREAD;
    vec3 groove = direction * e1 - (dv / w) * e2;
    float fade = fadeByRate(periodsPerPixel(groove / feed));
    groove = normalize(groove - N * dot(N, groove));
    T = normalize(cross(N, groove));
    float x = fract(phase) * 2.0 - 1.0;
    N = bump(N, groove * FEED_TILT * x * (1.0 - fade));
    varianceAcross += fade * FEED_VARIANCE;
    albedo *= 1.0 - PASS_RIM_DARKENING * exp(-pow((dv + radius) / (PASS_RIM_WIDTH * diameter), 2.0));
    albedo *= 1.0 + SPINDLE_TILT_BRIGHTNESS * sign(dv) * direction;
  } else if (na < WALL_COSINE) {
    brushedPattern(p, a, feed * FLUTE_SCALE, FLUTE_STRENGTH);
    float stepPhase = dot(p, a) / (diameter * DEPTH_STEP);
    float line = exp(-pow((fract(stepPhase + 0.5) - 0.5) * diameter * DEPTH_STEP
      / max(footprint, DEPTH_STEP_MIN_WIDTH), 2.0));
    albedo *= 1.0 - DEPTH_STEP_DARKENING * line;
  } else {
    vec3 acrossStep = normalize(e2 - N * dot(N, e2) + ACROSS_GUARD);
    T = normalize(cross(N, acrossStep));
    float fade = fadeByRate(periodsPerPixel(e2 / SCALLOP_STEP));
    float x = fract(dot(p, e2) / SCALLOP_STEP) * 2.0 - 1.0;
    N = bump(N, acrossStep * SCALLOP_TILT * x * (1.0 - fade));
    varianceAcross += fade * SCALLOP_VARIANCE;
  }
}
#endif

#if defined(LOOK_TURNED)
// Turning about the axis a through the middle of the model: the grooves of the tool's nose along the profile, around
// the axis.
// The tilt of the grooves, their variance zoomed out, the brightness that varies along the profile and its frequency.
const float TURN_TILT = 0.16;
const float TURN_VARIANCE = 0.012;
const float TURN_BRIGHTNESS = 0.04;
const float TURN_BRIGHTNESS_FREQUENCY = 0.7;
const float TURN_SEED = 1.3;
void turnedPattern(vec3 p, vec3 a, float feed) {
  vec3 d = p - uModelCenter;
  float h = dot(d, a);
  vec3 radial = d - a * h;
  float r = length(radial);
  vec3 outward = r > MIN_LENGTH ? radial / r : acrossAxis(a);
  T = tangentAlong(N, cross(a, outward));
  float nr = abs(dot(N, outward)), na = abs(dot(N, a));
  float fade = fadeByRate(periodsPerPixel((a * nr + outward * na) / feed));
  float phase = (h * nr + r * na) / feed;
  vec3 acrossGroove = normalize(cross(N, T));
  float x = fract(phase) * 2.0 - 1.0;
  N = bump(N, acrossGroove * TURN_TILT * x * (1.0 - fade));
  varianceAcross += fade * TURN_VARIANCE;
  albedo *= 1.0 + TURN_BRIGHTNESS * noiseWithGradient(vec3(phase * feed * TURN_BRIGHTNESS_FREQUENCY, 0.0, TURN_SEED)).x;
}
#endif

#if defined(LOOK_MARBLE)
// Marble: veins along a, bent by fractal noise, finer veins across them and a haze around the veins. A light marble
// gets dark veins, a dark one light veins.
const int MARBLE_OCTAVES = 5;
const int MARBLE_FINE_OCTAVES = 4;
// The scale and offset of the finer noise, the bending of the veins by the noise, the frequencies of the veins.
const float MARBLE_FINE_SCALE = 0.45;
const float MARBLE_FINE_OFFSET = 5.0;
const float VEIN_BENDING = 2.8;
const float VEIN_FREQUENCY = 2.4;
const float FINE_VEIN_SCALE = 0.7;
const float FINE_VEIN_BENDING = 3.5;
const float FINE_VEIN_FREQUENCY = 3.1;
// The veins fade where the pixel covers a hundredth of the texture.
const float VEIN_FADE_SIZE = 0.01;
// The widths of the veins (and how much wider zoomed out), of the fine veins, of the haze; their weights.
const float VEIN_WIDTH = 0.045;
const float VEIN_FADED_WIDTH = 0.15;
const float FINE_VEIN_WIDTH = 0.025;
const float FINE_VEIN_FADED_WIDTH = 0.1;
const float FINE_VEIN_WEIGHT = 0.35;
const float HAZE_WIDTH = 0.5;
const float HAZE_WEIGHT = 0.25;
// Veins show along the brighter regions of the finer noise: the least share, and the range of the noise.
const float VEIN_MIN_SHARE = 0.4;
const float VEIN_NOISE_RANGE = 0.3;
// The stone's own variation of brightness, the luminance below which a marble is dark, the vein colours of a light and
// of a dark marble, and the most the veins cover.
const float STONE_VARIATION = 0.2;
const float STONE_BASE = 0.9;
const float DARK_MARBLE = 0.2;
const float LIGHT_VEIN_SHARE = 0.3;
const vec3 DARK_MARBLE_VEIN = vec3(0.72, 0.72, 0.7);
const float MAX_VEIN_COVER = 0.75;
const vec3 LUMINANCE = vec3(0.2126, 0.7152, 0.0722);
void marblePattern(vec3 p, vec3 a, float scale) {
  vec4 w = fractalNoise(p / scale, MARBLE_OCTAVES);
  vec4 w2 = fractalNoise(p / (scale * MARBLE_FINE_SCALE) + MARBLE_FINE_OFFSET, MARBLE_FINE_OCTAVES);
  float v = sin((dot(p, a) / scale + VEIN_BENDING * w.x) * VEIN_FREQUENCY);
  float v2 = sin((dot(p, acrossAxis(a)) / (scale * FINE_VEIN_SCALE) + FINE_VEIN_BENDING * w2.x) * FINE_VEIN_FREQUENCY);
  float fade = fadeBySize(scale * VEIN_FADE_SIZE);
  float vein = (1.0 - smoothstep(0.0, VEIN_WIDTH + VEIN_FADED_WIDTH * fade, abs(v)))
    * (VEIN_MIN_SHARE + (1.0 - VEIN_MIN_SHARE) * smoothstep(-VEIN_NOISE_RANGE, VEIN_NOISE_RANGE, w2.x));
  float fine = (1.0 - smoothstep(0.0, FINE_VEIN_WIDTH + FINE_VEIN_FADED_WIDTH * fade, abs(v2))) * FINE_VEIN_WEIGHT;
  float haze = (1.0 - smoothstep(0.0, HAZE_WIDTH, abs(v))) * HAZE_WEIGHT;
  float luminance = dot(surfaceBase, LUMINANCE);
  vec3 veinColor = luminance > DARK_MARBLE ? surfaceBase * LIGHT_VEIN_SHARE : DARK_MARBLE_VEIN;
  vec3 stone = surfaceBase * (STONE_BASE + STONE_VARIATION * (0.5 + 0.5 * w.x));
  surfaceBase = mix(stone, veinColor, clamp(vein + fine + haze, 0.0, MAX_VEIN_COVER));
}
#endif

#if defined(LOOK_WOOD)
// Wood: growth rings around a trunk along a, off to one side of the model, the late wood of each ring darker, pores
// along the grain, under a varnish.
// Where the trunk's axis lies from the middle of the model, in its radii along the two directions across a.
const float TRUNK_OFFSET_FIRST = 0.85;
const float TRUNK_OFFSET_SECOND = 0.35;
// The rings wobble by noise of this scale (in ring widths) and strength; the noise is squeezed along the trunk.
const float RING_NOISE_SCALE = 5.0;
const float RING_NOISE_SQUEEZE = 0.85;
const float RING_WOBBLE = 1.6;
const int RING_OCTAVES = 3;
// The late wood: from which phase of a ring on it darkens, until where, and the phase where it ends; its mean share
// zoomed out.
const float LATE_START = 0.55;
const float LATE_FULL = 0.9;
const float LATE_END_START = 0.93;
const float LATE_MEAN = 0.3;
// The pores: their size in ring widths, their stretch along the grain, the noise range in which they show, and their
// darkening.
const float PORE_SIZE = 0.05;
const float PORE_STRETCH = 0.03;
const float PORE_LOW = 0.4;
const float PORE_HIGH = 0.8;
const float PORE_DARKENING = 0.3;
// The early wood's brightness, the late wood's, the large-scale variation (its scale in ring widths, octaves, range).
const float EARLY_WOOD = 1.15;
const float LATE_WOOD = 0.5;
const float WOOD_VARIATION_SCALE = 12.0;
const int WOOD_VARIATION_OCTAVES = 2;
const float WOOD_VARIATION_BASE = 0.92;
const float WOOD_VARIATION = 0.16;
// The late wood is rougher, up to this factor.
const float LATE_ROUGHENING = 1.8;
void woodPattern(vec3 p, vec3 a, float ringWidth, inout float a2) {
  vec3 e1 = acrossAxis(a), e2 = cross(a, e1);
  float modelRadius = length(uModelHalfExtent);
  vec3 d = p - uModelCenter - e1 * modelRadius * TRUNK_OFFSET_FIRST - e2 * modelRadius * TRUNK_OFFSET_SECOND;
  float h = dot(d, a);
  float r = length(d - a * h);
  vec3 squeezed = (p - a * dot(p, a) * RING_NOISE_SQUEEZE) / (ringWidth * RING_NOISE_SCALE);
  float ring = r / ringWidth + RING_WOBBLE * fractalNoise(squeezed, RING_OCTAVES).x;
  float fade = fadeByRate(periodsPerPixel((d - a * h) / max(r, MIN_LENGTH) / ringWidth));
  float f = fract(ring);
  float late = mix(smoothstep(LATE_START, LATE_FULL, f) * (1.0 - smoothstep(LATE_END_START, 1.0, f)), LATE_MEAN, fade);
  vec3 q = p / (ringWidth * PORE_SIZE);
  float along = dot(q, a);
  q += a * (along * PORE_STRETCH - along);
  float pore = smoothstep(PORE_LOW, PORE_HIGH, noiseWithGradient(q).x) * (1.0 - fadeBySize(ringWidth * PORE_SIZE));
  float variation = WOOD_VARIATION_BASE
    + WOOD_VARIATION * fractalNoise(p / (ringWidth * WOOD_VARIATION_SCALE), WOOD_VARIATION_OCTAVES).x;
  surfaceBase = mix(surfaceBase * EARLY_WOOD, surfaceBase * LATE_WOOD, late) * (1.0 - PORE_DARKENING * pore)
    * variation;
  T = tangentAlong(N, a);
  a2 = min(1.0, a2 * mix(1.0, LATE_ROUGHENING, late));
}
#endif

#if defined(LOOK_FLAKES)
// Glints of metallic flakes: a pixel covers n flakes (tiny mirrors) of size fs, each turned the right way with
// probability prob. The number that is, drawn from a Poisson distribution, relative to its mean: 1 on average,
// sparkling where few flakes are lucky. The cells follow the pixel's footprint (two levels blended); hq selects the
// draw per direction of the half vector, so that the flakes twinkle as the part turns.
// Above this mean the Poisson count is drawn as a normal distribution; the most terms of the direct sum below it.
const float POISSON_NORMAL_LIMIT = 15.0;
const int POISSON_MAX_TERMS = 40;
const float MIN_UNIFORM = 1e-7;
float poissonCount(float mean, vec3 r) {
  if (mean > POISSON_NORMAL_LIMIT) {
    float normal = sqrt(-2.0 * log(max(r.x, MIN_UNIFORM))) * cos(2.0 * PI * r.y);
    return max(0.0, floor(mean + sqrt(mean) * normal + 0.5));
  }
  float p = exp(-mean), cumulative = p, k = 0.0;
  for (int i = 0; i < POISSON_MAX_TERMS; i++) {
    if (r.z <= cumulative) break;
    k += 1.0;
    p *= mean / k;
    cumulative += p;
  }
  return k;
}
// Seeds of the cells per direction of the half vector, per kind of glint and per level.
const float GLINT_SEED_U = 101.0;
const float GLINT_SEED_V = 211.0;
const float GLINT_SEED_KIND = 7.0;
const float GLINT_SEED_LEVEL = 57.0;
const float GLINT_SEED_KIND_LEVEL = 3.0;
const float MIN_MEAN = 1e-6;
float glints(vec3 p, float flakeSize, float probability, vec2 halfCell, float seed) {
  float count = max(footprint * footprint / (flakeSize * flakeSize), 1.0);
  float mean = count * clamp(probability, 0.0, 1.0);
  float level = max(log2(footprint / flakeSize), 0.0), level0 = floor(level), t = level - level0;
  float g = 0.0;
  for (int i = 0; i < 2; i++) {
    float l = level0 + float(i);
    vec3 r = random3(floor(p / (flakeSize * exp2(l)))
      + vec3(halfCell.x * GLINT_SEED_U + seed * GLINT_SEED_KIND, halfCell.y * GLINT_SEED_V,
        l * GLINT_SEED_LEVEL + seed * GLINT_SEED_KIND_LEVEL));
    g += (i == 0 ? 1.0 - t : t) * poissonCount(mean, r) / max(mean, MIN_MEAN);
  }
  return g;
}
#endif
`;
