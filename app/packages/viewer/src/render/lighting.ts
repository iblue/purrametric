// The lighting of the shaded faces: the key light, fixed to the camera like a studio light beside the turntable, in a
// direction, strength and exposure the user may set, and the orthographic projection of the scene seen from it for its
// shadow map.
import type { Lighting, LightingRanges, Vec3 } from '../api';
import type { CameraBasis } from '../camera/camera';
import type { Bounds } from '../math/bounds';
import { boundsCenter, boundsDiagonal } from '../math/bounds';
import type { Mat4 } from '../math/mat4';
import { fromColumns, multiply } from '../math/mat4';
import { addScaled, cross, dot, normalize, perpendicular, scale } from '../math/vec3';

/**
 * The direction towards the key light in view space (x right, y up, z towards the viewer) of the default lighting:
 * upper left, in front of the model.
 */
export const KEY_DIRECTION: Vec3 = normalize([-0.42, 0.62, 0.66]);

/** The key light's radiance at full strength, slightly warm against the neutral studio. */
export const KEY_COLOR: Vec3 = [2.6, 2.55, 2.5];

/** The key light's angular radius (radians, as a sphere light): its highlight is a soft disc, not a point. */
export const KEY_RADIUS = 0.14;

/** The exposure applied before tone mapping at an exposure of 0 stops: the studio's radiance is calibrated for 1. */
export const EXPOSURE = 1;

/**
 * The lighting of the studio as calibrated: the key light upper left in front ([`KEY_DIRECTION`]), at full strength,
 * the studio's light at full strength, no correction of the exposure, shadows and ambient occlusion on.
 */
export const DEFAULT_LIGHTING: Lighting = {
  exposure: 0,
  keyAzimuth: Math.atan2(KEY_DIRECTION[0], KEY_DIRECTION[2]),
  keyElevation: Math.atan2(KEY_DIRECTION[1], Math.hypot(KEY_DIRECTION[0], KEY_DIRECTION[2])),
  keyStrength: 1,
  environment: 1,
  shadows: true,
  ambientOcclusion: true,
};

/**
 * The exposure a user may choose, in stops each way: four times brighter or darker than calibrated, beyond which the
 * tone mapper leaves only white or black.
 */
const EXPOSURE_STOPS = 2;

/** The largest factor on the strength of the key light and of the studio's light: twice as calibrated. */
const MAX_STRENGTH = 2;

/**
 * The ranges of the settings of the lighting the UI offers: the exposure in stops, the key light all around the view
 * and from straight below to straight above, its strength and that of the studio from none to twice the calibrated.
 * The viewer clamps every setting to its range.
 */
export const LIGHTING_RANGES: LightingRanges = {
  exposure: { min: -EXPOSURE_STOPS, max: EXPOSURE_STOPS },
  keyAzimuth: { min: -Math.PI, max: Math.PI },
  keyElevation: { min: -Math.PI / 2, max: Math.PI / 2 },
  keyStrength: { min: 0, max: MAX_STRENGTH },
  environment: { min: 0, max: MAX_STRENGTH },
};

/** A setting clamped to its range; the default for one that is not finite. */
function clampSetting(value: number, range: { readonly min: number; readonly max: number }, fallback: number): number {
  return Number.isFinite(value) ? Math.min(range.max, Math.max(range.min, value)) : fallback;
}

/**
 * A lighting with every setting in its range (see [`LIGHTING_RANGES`]); a setting that is not finite takes the
 * default's.
 *
 * # Cost
 * Constant.
 */
export function clampedLighting(lighting: Lighting): Lighting {
  const r = LIGHTING_RANGES;
  const d = DEFAULT_LIGHTING;
  return {
    exposure: clampSetting(lighting.exposure, r.exposure, d.exposure),
    keyAzimuth: clampSetting(lighting.keyAzimuth, r.keyAzimuth, d.keyAzimuth),
    keyElevation: clampSetting(lighting.keyElevation, r.keyElevation, d.keyElevation),
    keyStrength: clampSetting(lighting.keyStrength, r.keyStrength, d.keyStrength),
    environment: clampSetting(lighting.environment, r.environment, d.environment),
    shadows: lighting.shadows,
    ambientOcclusion: lighting.ambientOcclusion,
  };
}

/**
 * The direction towards the key light in view space for a lighting: turned by the azimuth from straight towards the
 * viewer to the right, and raised by the elevation towards the top of the view. [`DEFAULT_LIGHTING`] gives
 * [`KEY_DIRECTION`].
 */
export function keyDirection(lighting: Lighting): Vec3 {
  const across = Math.cos(lighting.keyElevation);
  return [
    Math.sin(lighting.keyAzimuth) * across,
    Math.sin(lighting.keyElevation),
    Math.cos(lighting.keyAzimuth) * across,
  ];
}

/** The key light's radiance for a lighting: [`KEY_COLOR`] times its strength. */
export function keyColor(lighting: Lighting): Vec3 {
  return scale(KEY_COLOR, lighting.keyStrength);
}

/** The factor on the radiance before tone mapping for a lighting: [`EXPOSURE`] times two to the power of its stops. */
export function exposureFactor(lighting: Lighting): number {
  return EXPOSURE * 2 ** lighting.exposure;
}

/** The shadow map's box around the scene is this much larger than its bounding sphere, so that no face touches it. */
const SHADOW_BOUNDS_MARGIN = 1.02;

/** The least radius of the shadow map's box, in millimetres, so that a scene of one point still has a projection. */
const MIN_SHADOW_RADIUS = 1e-3;

/**
 * The direction towards the key light in world coordinates, for a camera with the given basis and the direction in
 * view space (see [`keyDirection`]).
 */
export function keyLightWorld(basis: CameraBasis, direction: Vec3): Vec3 {
  const [r, u, b] = direction;
  return normalize(addScaled(addScaled(scale(basis.right, r), basis.up, u), basis.back, b));
}

/** What the shadow pass and the shading need from the key light's view of the scene. */
export interface ShadowProjection {
  /** From world to the light's clip coordinates, for rendering the shadow map. */
  readonly viewProjection: Mat4;
  /** From world to the shadow map's texture coordinates and depth in [0, 1], for looking it up. */
  readonly textureMatrix: Mat4;
  /** The world size of one texel of the shadow map, in millimetres. */
  readonly texel: number;
}

/**
 * The orthographic projection along the direction `light` (towards the light) that covers the sphere around `scene`,
 * on a shadow map of `mapSize` texels.
 */
export function shadowProjection(light: Vec3, scene: Bounds, mapSize: number): ShadowProjection {
  const c = boundsCenter(scene);
  const radius = Math.max(MIN_SHADOW_RADIUS, boundsDiagonal(scene) / 2) * SHADOW_BOUNDS_MARGIN;
  const z = light;
  const x = perpendicular(z);
  const y = cross(z, x);
  const k = 1 / radius;
  const viewProjection = fromColumns(
    [x[0] * k, y[0] * k, -z[0] * k],
    [x[1] * k, y[1] * k, -z[1] * k],
    [x[2] * k, y[2] * k, -z[2] * k],
    [-dot(c, x) * k, -dot(c, y) * k, dot(c, z) * k],
  );
  const half = 1 / 2;
  const toTexture = fromColumns([half, 0, 0], [0, half, 0], [0, 0, half], [half, half, half]);
  return { viewProjection, textureMatrix: multiply(toTexture, viewProjection), texel: (2 * radius) / mapSize };
}
