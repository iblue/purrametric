// The key light: fixed to the camera like a studio light beside the turntable, and the orthographic projection of the
// scene seen from it for its shadow map.
import type { Vec3 } from '../api';
import type { CameraBasis } from '../camera/camera';
import type { Bounds } from '../math/bounds';
import { boundsCenter, boundsDiagonal } from '../math/bounds';
import type { Mat4 } from '../math/mat4';
import { fromColumns, multiply } from '../math/mat4';
import { addScaled, cross, dot, normalize, scale, X_AXIS, Y_AXIS } from '../math/vec3';

/** The direction towards the key light in view space: upper left, in front of the model. */
export const KEY_DIRECTION: Vec3 = normalize([-0.42, 0.62, 0.66]);

/** The key light's radiance, slightly warm against the neutral studio. */
export const KEY_COLOR: Vec3 = [2.6, 2.55, 2.5];

/** The key light's angular radius (radians, as a sphere light): its highlight is a soft disc, not a point. */
export const KEY_RADIUS = 0.14;

/** The exposure applied before tone mapping: the studio's radiance is calibrated for 1. */
export const EXPOSURE = 1;

/** The shadow map's box around the scene is this much larger than its bounding sphere, so that no face touches it. */
const SHADOW_BOUNDS_MARGIN = 1.02;

/** The least radius of the shadow map's box, in millimetres, so that a scene of one point still has a projection. */
const MIN_SHADOW_RADIUS = 1e-3;

/** Above this absolute cosine with the world's y axis the light's frame is built around x instead. */
const POLE_COSINE = 0.9;

/** The direction towards the key light in world coordinates, for a camera with the given basis. */
export function keyLightWorld(basis: CameraBasis): Vec3 {
  const [r, u, b] = KEY_DIRECTION;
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
  const x = normalize(cross(Math.abs(z[1]) < POLE_COSINE ? Y_AXIS : X_AXIS, z));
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
