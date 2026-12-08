// GLSL of the studio light: the procedural photo studio and the passes that prefilter it once into the cube maps and
// the table the surface shader reads (split-sum image based lighting).
import { FULLSCREEN_VERTEX, HEADER, MICROFACET } from './common';

/** The direction of a cube-map texel (the GL conventions of the six faces) from the fragment's position. */
const CUBE_DIRECTION = `
uniform int uFace;
uniform float uSize;
vec3 cubeDirection(vec2 fragment) {
  vec2 q = fragment / uSize * 2.0 - 1.0;
  float u = q.x, v = q.y;
  if (uFace == 0) return normalize(vec3(1.0, -v, -u));
  if (uFace == 1) return normalize(vec3(-1.0, -v, u));
  if (uFace == 2) return normalize(vec3(u, 1.0, v));
  if (uFace == 3) return normalize(vec3(u, -1.0, -v));
  if (uFace == 4) return normalize(vec3(u, -v, 1.0));
  return normalize(vec3(-u, -v, -1.0));
}
`;

/**
 * The studio in view space (x right, y up, z towards the viewer), fixed to the camera like lights around a turntable:
 * a grey cyclorama with a lighter ceiling, a darker band at the horizon and a mid-grey floor, lit by softboxes. The
 * round key light is not part of it: it is an analytic light with a shadow.
 *
 * The values are linear radiances for an exposure of 1 (see `EXPOSURE`), chosen by eye against the key light (radiance
 * 2.6, see `KEY_COLOR`) and the tone mapper, which starts to compress at 0.76: the cyclorama stays below 1, so that it
 * reads as greys and the model's shading stays visible in its reflection; the softboxes lie well above 1, so that
 * their reflections become white highlights even after the prefiltering spreads them over a rough surface. Directions
 * need not have unit length (the shader normalizes them); extents are half sizes in the plane at unit distance, i.e.
 * tangents of half angles.
 */
const STUDIO = `
// A rectangular softbox: its direction from the model, the up direction of its long side, its half extents (in the
// plane at unit distance), the width of its soft edge, and its radiance.
struct Softbox { vec3 direction; vec3 up; float halfWidth; float halfHeight; float softness; vec3 radiance; };
const vec3 UP_Y = vec3(0.0, 1.0, 0.0);
const vec3 UP_Z = vec3(0.0, 0.0, 1.0);
// A white bounce card behind the camera (positive z): what the faces turned to the viewer reflect. Large (about 74° by
// 53°) and very soft (no visible edge), and dim, below 1, so that a face seen head-on gets a faint even sheen that does
// not wash out its shading.
const Softbox BOUNCE_CARD = Softbox(vec3(0.25, 0.3, 1.0), UP_Y, 0.75, 0.5, 0.45, vec3(0.42, 0.43, 0.45));
// Two tall strips left and right, a little behind the model: the bright lines along cylinders and rounds. Narrow
// (about 9° and 7° wide) with sharp edges, so that their reflection is a crisp line; tall (about 84°), so that the
// line runs along the whole round. Being narrow, they need a high radiance to carry the energy of a broad box: their
// radiance times their area is about 1.8 and 1.0, of the order of the other boxes. The left one is brighter, so that
// the two sides of a round differ and it shows the key light's direction (upper left).
const Softbox LEFT_STRIP = Softbox(vec3(-0.97, 0.08, -0.12), UP_Y, 0.075, 0.9, 0.02, vec3(6.5));
const Softbox RIGHT_STRIP = Softbox(vec3(0.94, 0.14, -0.3), UP_Y, 0.06, 0.85, 0.02, vec3(4.8));
// A wide box overhead: the light on the top faces. The most energy of all boxes (radiance times area about 2.5), so
// that faces turned up read brightest, as under a studio ceiling.
const Softbox OVERHEAD = Softbox(vec3(0.05, 0.97, 0.25), UP_Z, 0.6, 0.25, 0.04, vec3(4.2));
// A fill in front on the right, opposite the key light: it opens the key light's shadow side. Its radiance is below
// the key light's, and it is slightly cool against the warm key, so that the two sides differ in temperature too.
const Softbox FRONT_FILL = Softbox(vec3(0.72, 0.28, 0.63), UP_Y, 0.28, 0.4, 0.05, vec3(2.0, 2.02, 2.1));
// A rim light behind the model and above it: it separates the model's outline from the background, as bright as the
// key light, so that the outline holds against the lit faces.
const Softbox BACK_RIM = Softbox(vec3(-0.2, 0.42, -0.88), UP_Y, 0.4, 0.22, 0.05, vec3(2.6));
// How much darker a softbox's diffuser is at its border than at its centre, as a real diffuser: 15 %, so that a
// highlight has a gradient without a visible ring.
const float DIFFUSER_FALLOFF = 0.15;

// The cyclorama: wall colour at the horizon and towards the ceiling, floor colour far and near, and the heights
// (sines of the elevation) between which they blend. The wall is a mid grey that brightens upwards (faces turned up
// reflect a light ceiling), the floor darker (faces turned down are darker, which grounds the model); the walls blend
// over nearly the whole upper hemisphere, the floor from 12° below the horizon to straight down.
const vec3 WALL_HORIZON = vec3(0.3, 0.31, 0.33);
const vec3 WALL_CEILING = vec3(0.62, 0.64, 0.67);
const vec2 WALL_BLEND = vec2(0.05, 0.95);
const vec3 FLOOR_FAR = vec3(0.16, 0.162, 0.168);
const vec3 FLOOR_NEAR = vec3(0.34, 0.345, 0.35);
const vec2 FLOOR_BLEND = vec2(-0.2, -1.0);
// Half the height (sine of the elevation, about 3°) over which wall and floor meet.
const float HORIZON_BLEND = 0.05;
// The dark band at the horizon, which reflects on flat and cylindrical faces as a line that shows their orientation,
// as the horizon in a studio photograph: it darkens by its depth at the horizon and falls off as exp(-h² · sharpness),
// to half at h = sqrt(ln 2 / 700) ≈ 0.03, about 1.8° of elevation: a thin line.
const float HORIZON_BAND_DEPTH = 0.7;
const float HORIZON_BAND_SHARPNESS = 700.0;

float softbox(vec3 d, Softbox box) {
  vec3 c = normalize(box.direction);
  float t = dot(d, c);
  if (t <= 0.0) return 0.0;
  vec3 x = normalize(cross(box.up, c)), y = cross(c, x);
  vec3 p = d / t - c;
  float u = abs(dot(p, x)), v = abs(dot(p, y));
  float hw = box.halfWidth, hh = box.halfHeight, s = box.softness;
  float m = (1.0 - smoothstep(hw - s, hw + s, u)) * (1.0 - smoothstep(hh - s, hh + s, v));
  return m * (1.0 - DIFFUSER_FALLOFF * (u * u / (hw * hw) + v * v / (hh * hh)));
}

vec3 studio(vec3 d) {
  float h = d.y;
  vec3 c = mix(WALL_HORIZON, WALL_CEILING, smoothstep(WALL_BLEND.x, WALL_BLEND.y, h));
  vec3 floorColor = mix(FLOOR_FAR, FLOOR_NEAR, smoothstep(FLOOR_BLEND.x, FLOOR_BLEND.y, h));
  c = mix(floorColor, c, smoothstep(-HORIZON_BLEND, HORIZON_BLEND, h));
  c *= 1.0 - HORIZON_BAND_DEPTH * exp(-h * h * HORIZON_BAND_SHARPNESS);
  c += BOUNCE_CARD.radiance * softbox(d, BOUNCE_CARD);
  c += LEFT_STRIP.radiance * softbox(d, LEFT_STRIP);
  c += RIGHT_STRIP.radiance * softbox(d, RIGHT_STRIP);
  c += OVERHEAD.radiance * softbox(d, OVERHEAD);
  c += FRONT_FILL.radiance * softbox(d, FRONT_FILL);
  c += BACK_RIM.radiance * softbox(d, BACK_RIM);
  return c;
}
`;

/**
 * The level of the source's mip chain an importance sample reads (filtered importance sampling): the texel whose solid
 * angle matches the sample's share of the hemisphere, one level coarser to hide the remaining noise.
 */
const SAMPLE_LEVEL = `
uniform samplerCube uSource;
uniform float uSourceSize;
// Keeps the level finite where the density of a sample vanishes.
const float MIN_DENSITY = 1e-4;
// One level coarser than the solid angle asks for.
const float LEVEL_BIAS = 1.0;
float sampleLevel(float density, uint samples) {
  float texelSolidAngle = 4.0 * PI / (6.0 * uSourceSize * uSourceSize);
  float sampleSolidAngle = 1.0 / (float(samples) * (density + MIN_DENSITY));
  return max(0.5 * log2(sampleSolidAngle / texelSolidAngle) + LEVEL_BIAS, 0.0);
}
`;

/** Renders the studio into a face of a cube map. */
export const STUDIO_FRAGMENT = `${HEADER}
${CUBE_DIRECTION}
${STUDIO}
out vec4 outColor;
void main() { outColor = vec4(studio(cubeDirection(gl_FragCoord.xy)), 1.0); }
`;

/** Prefilters the studio for one roughness: the GGX lobe around each direction (split sum, N = V = R). */
export const PREFILTER_FRAGMENT = `${HEADER}
${MICROFACET}
${CUBE_DIRECTION}
${SAMPLE_LEVEL}
uniform float uRoughness;
uniform int uSamples;
// Keeps the division finite for a texel without a sample above its horizon.
const float MIN_WEIGHT = 1e-4;
out vec4 outColor;
void main() {
  vec3 N = cubeDirection(gl_FragCoord.xy);
  mat3 F = frameAround(N);
  float a = uRoughness * uRoughness;
  vec3 sum = vec3(0.0);
  float weight = 0.0;
  uint n = uint(uSamples);
  for (uint i = 0u; i < n; i++) {
    vec3 H = F * sampleGgx(hammersley(i, n), a);
    vec3 L = normalize(2.0 * dot(N, H) * H - N);
    float NoL = dot(N, L);
    if (NoL <= 0.0) continue;
    // With N = V the density of L is D / 4.
    float density = distributionGgx(max(dot(N, H), 0.0), a) / 4.0;
    sum += textureLod(uSource, L, sampleLevel(density, n)).rgb * NoL;
    weight += NoL;
  }
  outColor = vec4(sum / max(weight, MIN_WEIGHT), 1.0);
}
`;

/** The cosine-weighted irradiance around each direction, stored as radiance (E / π). */
export const IRRADIANCE_FRAGMENT = `${HEADER}
${MICROFACET}
${CUBE_DIRECTION}
${SAMPLE_LEVEL}
// Samples of the hemisphere per texel. The irradiance is smooth and evaluated at few texels, which affords the samples
// that bring its mean error below a hundredth of the studio's radiance.
const uint IRRADIANCE_SAMPLES = 1024u;
out vec4 outColor;
void main() {
  vec3 N = cubeDirection(gl_FragCoord.xy);
  mat3 F = frameAround(N);
  vec3 sum = vec3(0.0);
  for (uint i = 0u; i < IRRADIANCE_SAMPLES; i++) {
    vec2 xi = hammersley(i, IRRADIANCE_SAMPLES);
    float phi = 2.0 * PI * xi.x, c = sqrt(1.0 - xi.y), s = sqrt(xi.y);
    vec3 L = F * vec3(cos(phi) * s, sin(phi) * s, c);
    sum += textureLod(uSource, L, sampleLevel(c / PI, IRRADIANCE_SAMPLES)).rgb;
  }
  outColor = vec4(sum / float(IRRADIANCE_SAMPLES), 1.0);
}
`;

/** The split-sum table of the specular reflectance: scale and bias of f0 by (NoV, roughness). */
export const REFLECTANCE_TABLE_FRAGMENT = `${HEADER}
${MICROFACET}
uniform float uSize;
// Samples of the lobe per entry; computed once.
const uint TABLE_SAMPLES = 512u;
// Schlick's exponent of the Fresnel term.
const float SCHLICK_EXPONENT = 5.0;
out vec4 outColor;
void main() {
  float NoV = gl_FragCoord.x / uSize, roughness = gl_FragCoord.y / uSize, a = roughness * roughness;
  vec3 V = vec3(sqrt(1.0 - NoV * NoV), 0.0, NoV);
  float A = 0.0, B = 0.0;
  for (uint i = 0u; i < TABLE_SAMPLES; i++) {
    vec3 H = sampleGgx(hammersley(i, TABLE_SAMPLES), a);
    vec3 L = 2.0 * dot(V, H) * H - V;
    float NoL = max(L.z, 0.0), NoH = max(H.z, 0.0), VoH = max(dot(V, H), 0.0);
    if (NoL <= 0.0) continue;
    float g = 4.0 * visibilitySmith(NoV, NoL, a) * NoL * VoH / NoH;
    float fc = pow(1.0 - VoH, SCHLICK_EXPONENT);
    A += (1.0 - fc) * g;
    B += fc * g;
  }
  outColor = vec4(A / float(TABLE_SAMPLES), B / float(TABLE_SAMPLES), 0.0, 1.0);
}
`;

/**
 * Copies a cube map into a face of a larger one, filtered bilinearly: a prefiltered texture evaluated at the size its
 * lobe needs fills a level of a larger size.
 */
export const RESAMPLE_FRAGMENT = `${HEADER}
${CUBE_DIRECTION}
uniform samplerCube uSource;
out vec4 outColor;
void main() { outColor = vec4(textureLod(uSource, cubeDirection(gl_FragCoord.xy), 0.0).rgb, 1.0); }
`;

/** The fullscreen vertex shader the passes above run with. */
export const ENVIRONMENT_VERTEX = FULLSCREEN_VERTEX;
