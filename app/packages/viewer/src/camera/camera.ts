// The orthographic camera: its pose (orientation, target, visible height), the matrices and projections it defines,
// and the navigation steps (orbit, pan, zoom, fit) as pure functions from pose to pose.
import type { CameraState, ScreenPoint, StandardView, Vec3 } from '../api';
import type { Bounds } from '../math/bounds';
import { boundsCenter, boundsDiagonal } from '../math/bounds';
import type { Frame } from '../math/frame';
import type { Mat4 } from '../math/mat4';
import { fromColumns, multiply } from '../math/mat4';
import type { Quat } from '../math/quat';
import { fromAxisAngle, lookingAlong, multiply as multiplyQuat, normalizeQuat, rotate } from '../math/quat';
import type { Ray } from '../math/ray';
import { add, addScaled, dot, length, scale, sub, X_AXIS, Y_AXIS, Z_AXIS, ZERO } from '../math/vec3';

/**
 * Where the camera looks from. Invariant: `orientation` is a unit quaternion and `height` lies in
 * [`MIN_HEIGHT`, `MAX_HEIGHT`]; the functions of this module establish it.
 */
export interface CameraPose {
  /** The rotation from world axes to the camera's right, up and back (towards the viewer) directions. */
  readonly orientation: Quat;
  /** The point in the middle of the view. */
  readonly target: Vec3;
  /** The world height the view shows, in millimetres. */
  readonly height: number;
}

/** The size of the view in CSS pixels. Invariant: both are positive; established by the viewer's resize. */
export interface Viewport {
  readonly width: number;
  readonly height: number;
}

/** The camera's directions in world coordinates: a right-handed orthonormal basis. */
export interface CameraBasis {
  readonly right: Vec3;
  readonly up: Vec3;
  /** Towards the viewer: the camera looks along `−back`. */
  readonly back: Vec3;
}

/**
 * The visible height before anything is fitted, in millimetres: a part of hand size, the most common size of a part,
 * fills a good share of the view.
 */
export const INITIAL_HEIGHT = 250;

/**
 * The smallest visible height, in millimetres: one micrometre, ten times finer than the finest feature a part has; the
 * single precision of the GPU still resolves it near the origin.
 */
export const MIN_HEIGHT = 1e-3;

/** The largest visible height, in millimetres: a kilometre, beyond any part. */
export const MAX_HEIGHT = 1e6;

/** Radians the view turns per pixel the pointer moves while orbiting: a drag across a typical view turns it once. */
export const ORBIT_RADIANS_PER_PIXEL = 0.008;

/** How much larger the fitted view is than the model's extent on screen: a margin of an eighth on each side. */
export const FIT_MARGIN = 1.25;

/** The smallest visible height a fit chooses, in millimetres, so that a single point still gives a usable view. */
export const MIN_FIT_HEIGHT = 1;

/**
 * The smallest radius of the scene the depth range covers, in millimetres, so that a tiny model leaves room for base
 * planes and sketches around it.
 */
const MIN_SCENE_RADIUS = 100;

/** The radius of the depth range of an empty scene, in millimetres: room for the base planes and a first sketch. */
const EMPTY_SCENE_RADIUS = 500;

/** How many scene radii the camera reaches in depth on each side of the target: the model fits even when panned. */
const SCENE_DEPTH_FACTOR = 4;

/**
 * How many distances of the target from the origin the depth reaches at least, plus [`DEPTH_MARGIN`]: a view panned far
 * from the model still covers it.
 */
const TARGET_DEPTH_FACTOR = 2;

/** Depth beyond twice the target's distance, in millimetres: the base planes around the origin stay in range. */
const DEPTH_MARGIN = 1000;

/**
 * The right, up and back directions of a camera with the given orientation, in world coordinates.
 *
 * # Preconditions
 * `orientation` is a unit quaternion.
 */
export function orientationBasis(orientation: Quat): CameraBasis {
  return {
    right: rotate(orientation, X_AXIS),
    up: rotate(orientation, Y_AXIS),
    back: rotate(orientation, Z_AXIS),
  };
}

/** The camera's right, up and back directions in world coordinates. */
export function cameraBasis(pose: CameraPose): CameraBasis {
  return orientationBasis(pose.orientation);
}

/** The world size of one CSS pixel, in millimetres. */
export function pixelSize(pose: CameraPose, viewport: Viewport): number {
  return pose.height / viewport.height;
}

/**
 * How far the view reaches in depth on each side of the target, in millimetres: the near and far planes lie at that
 * distance in front of and behind it. It covers the scene and the region around the origin.
 */
export function depthReach(pose: CameraPose, scene: Bounds | null): number {
  const radius =
    scene === null
      ? EMPTY_SCENE_RADIUS
      : Math.max(MIN_SCENE_RADIUS, boundsDiagonal(scene) + length(boundsCenter(scene)));
  return Math.max(radius * SCENE_DEPTH_FACTOR, length(pose.target) * TARGET_DEPTH_FACTOR + DEPTH_MARGIN);
}

/** The matrix from world to camera coordinates (x right, y up, z towards the viewer, origin at the target). */
export function viewMatrix(pose: CameraPose): Mat4 {
  const { right: r, up: u, back: b } = cameraBasis(pose);
  const t = pose.target;
  return fromColumns([r[0], u[0], b[0]], [r[1], u[1], b[1]], [r[2], u[2], b[2]], [-dot(r, t), -dot(u, t), -dot(b, t)]);
}

/**
 * The orthographic projection from camera to clip coordinates: the visible height `pose.height`, the width by the
 * viewport's aspect, depth from `+reach` (near) to `−reach` (far).
 */
export function projectionMatrix(pose: CameraPose, viewport: Viewport, reach: number): Mat4 {
  const halfHeight = pose.height / 2;
  const halfWidth = halfHeight * (viewport.width / viewport.height);
  return fromColumns([1 / halfWidth, 0, 0], [0, 1 / halfHeight, 0], [0, 0, -1 / reach], ZERO);
}

/** The product of projection and view: from world to clip coordinates. */
export function viewProjectionMatrix(pose: CameraPose, viewport: Viewport, reach: number): Mat4 {
  return multiply(projectionMatrix(pose, viewport, reach), viewMatrix(pose));
}

/**
 * Projects points to the screen: world points, or the points of a frame given in its coordinates (e.g. those of a
 * placed definition). The pose, the viewport and the frame are taken apart once, so that loops over many points project
 * without allocation.
 */
export class ScreenProjection {
  private readonly rx: number;
  private readonly ry: number;
  private readonly rz: number;
  private readonly ux: number;
  private readonly uy: number;
  private readonly uz: number;
  private readonly bx: number;
  private readonly by: number;
  private readonly bz: number;
  private readonly tx: number;
  private readonly ty: number;
  private readonly tz: number;
  /** CSS pixels per millimetre. */
  private readonly pixelsPerUnit: number;
  private readonly halfWidth: number;
  private readonly halfHeight: number;

  /**
   * Takes the pose and the viewport apart for projecting the points given in the coordinates of `frame`, world points
   * where it is none: the camera's axes and target are taken into the frame, which a frame with orthonormal axes keeps
   * the distances of (mirrored or not).
   *
   * # Preconditions
   * The pose's orientation is a unit quaternion and its height positive; the viewport has a positive size; the axes of
   * `frame` are orthonormal.
   */
  constructor(pose: CameraPose, viewport: Viewport, frame: Frame | null = null) {
    const basis = cameraBasis(pose);
    const into = (direction: Vec3): Vec3 =>
      frame === null ? direction : [dot(direction, frame.x), dot(direction, frame.y), dot(direction, frame.z)];
    [this.rx, this.ry, this.rz] = into(basis.right);
    [this.ux, this.uy, this.uz] = into(basis.up);
    [this.bx, this.by, this.bz] = into(basis.back);
    [this.tx, this.ty, this.tz] = frame === null ? pose.target : into(sub(pose.target, frame.origin));
    this.pixelsPerUnit = viewport.height / pose.height;
    this.halfWidth = viewport.width / 2;
    this.halfHeight = viewport.height / 2;
  }

  /** The horizontal screen position of a point, CSS pixels from the left. */
  x(px: number, py: number, pz: number): number {
    const d = (px - this.tx) * this.rx + (py - this.ty) * this.ry + (pz - this.tz) * this.rz;
    return this.halfWidth + d * this.pixelsPerUnit;
  }

  /** The vertical screen position of a point, CSS pixels from the top. */
  y(px: number, py: number, pz: number): number {
    const d = (px - this.tx) * this.ux + (py - this.ty) * this.uy + (pz - this.tz) * this.uz;
    return this.halfHeight - d * this.pixelsPerUnit;
  }

  /** How far a point lies in front of the target towards the viewer, in millimetres. */
  depth(px: number, py: number, pz: number): number {
    return (px - this.tx) * this.bx + (py - this.ty) * this.by + (pz - this.tz) * this.bz;
  }

  /** The screen position of a point. */
  point(p: Vec3): ScreenPoint {
    return { x: this.x(p[0], p[1], p[2]), y: this.y(p[0], p[1], p[2]) };
  }
}

/** The world point on the plane through the target, perpendicular to the view, under a screen position. */
function pointAtTargetDepth(pose: CameraPose, viewport: Viewport, at: ScreenPoint): Vec3 {
  const { right, up } = cameraBasis(pose);
  const s = pixelSize(pose, viewport);
  const dx = (at.x - viewport.width / 2) * s;
  const dy = (viewport.height / 2 - at.y) * s;
  return addScaled(addScaled(pose.target, right, dx), up, dy);
}

/**
 * The ray through a screen position, from the near plane (`reach` in front of the target) into the view.
 *
 * # Preconditions
 * `reach` is the depth reach of the current scene ([`depthReach`]).
 */
export function screenRay(pose: CameraPose, viewport: Viewport, reach: number, at: ScreenPoint): Ray {
  const { back } = cameraBasis(pose);
  return { origin: addScaled(pointAtTargetDepth(pose, viewport, at), back, reach), direction: scale(back, -1) };
}

/** Clamps a visible height to [`MIN_HEIGHT`, `MAX_HEIGHT`]. */
function clampHeight(height: number): number {
  return Math.min(MAX_HEIGHT, Math.max(MIN_HEIGHT, height));
}

/**
 * The pose after turning the view by a pointer movement of (dx, dy) CSS pixels about `pivot`: horizontal movement turns
 * about the screen's vertical, vertical movement about its horizontal, so that the model follows the pointer.
 */
export function orbit(pose: CameraPose, dx: number, dy: number, pivot: Vec3): CameraPose {
  const { right, up } = cameraBasis(pose);
  const turn = multiplyQuat(
    fromAxisAngle(right, -dy * ORBIT_RADIANS_PER_PIXEL),
    fromAxisAngle(up, -dx * ORBIT_RADIANS_PER_PIXEL),
  );
  return {
    orientation: normalizeQuat(multiplyQuat(turn, pose.orientation)),
    target: add(pivot, rotate(turn, sub(pose.target, pivot))),
    height: pose.height,
  };
}

/** The pose after moving the view with the pointer by (dx, dy) CSS pixels: the model follows the pointer. */
export function pan(pose: CameraPose, viewport: Viewport, dx: number, dy: number): CameraPose {
  const { right, up } = cameraBasis(pose);
  const s = pixelSize(pose, viewport);
  return { ...pose, target: addScaled(addScaled(pose.target, right, -dx * s), up, dy * s) };
}

/**
 * The pose after scaling the visible height by `factor` (below 1 zooms in) about a screen position: the world point
 * under it stays under it. The height stays within [`MIN_HEIGHT`, `MAX_HEIGHT`].
 *
 * # Preconditions
 * `factor` is positive.
 */
export function zoomAt(pose: CameraPose, viewport: Viewport, at: ScreenPoint, factor: number): CameraPose {
  const fixed = pointAtTargetDepth(pose, viewport, at);
  const height = clampHeight(pose.height * factor);
  const effective = height / pose.height;
  return { ...pose, target: add(fixed, scale(sub(pose.target, fixed), effective)), height };
}

/**
 * The pose with the given orientation that shows all `points` centred, with [`FIT_MARGIN`]; without points the initial
 * target and height.
 *
 * # Cost
 * O(n) for n points.
 */
export function fitPose(orientation: Quat, points: readonly Vec3[], viewport: Viewport): CameraPose {
  if (points.length === 0) {
    return { orientation, target: ZERO, height: INITIAL_HEIGHT };
  }
  const { right, up } = orientationBasis(orientation);
  const mean = scale(
    points.reduce((sum, p) => add(sum, p), ZERO),
    1 / points.length,
  );
  let x0 = Infinity;
  let x1 = -Infinity;
  let y0 = Infinity;
  let y1 = -Infinity;
  for (const p of points) {
    const d = sub(p, mean);
    x0 = Math.min(x0, dot(d, right));
    x1 = Math.max(x1, dot(d, right));
    y0 = Math.min(y0, dot(d, up));
    y1 = Math.max(y1, dot(d, up));
  }
  const target = addScaled(addScaled(mean, right, (x0 + x1) / 2), up, (y0 + y1) / 2);
  const aspect = viewport.width / viewport.height;
  const height = clampHeight(Math.max(MIN_FIT_HEIGHT, Math.max(y1 - y0, (x1 - x0) / aspect) * FIT_MARGIN));
  return { orientation, target, height };
}

/** The outward normals of the six sides of the model: its front faces −y, its right +x, its top +z. */
const FRONT: Vec3 = [0, -1, 0];
const BACK: Vec3 = Y_AXIS;
const LEFT: Vec3 = [-1, 0, 0];
const RIGHT: Vec3 = X_AXIS;
const TOP: Vec3 = Z_AXIS;
const BOTTOM: Vec3 = [0, 0, -1];

/** The direction from between sides of the model: the sum of their normals. */
function between(...sides: readonly Vec3[]): Vec3 {
  return sides.reduce((sum, side) => add(sum, side), ZERO);
}

/**
 * The direction towards the viewer of each standard view: the sum of the outward normals of the sides of the model it
 * shows. Every component is therefore −1, 0 or 1, and as many are not 0 as the view shows sides: one for a view
 * straight at a side, two for a view from between two sides, three for an isometric view. The 26 views are all the
 * directions of this form.
 */
export const STANDARD_VIEW_DIRECTIONS: Readonly<Record<StandardView, Vec3>> = {
  front: FRONT,
  back: BACK,
  left: LEFT,
  right: RIGHT,
  top: TOP,
  bottom: BOTTOM,
  frontLeft: between(FRONT, LEFT),
  frontRight: between(FRONT, RIGHT),
  backLeft: between(BACK, LEFT),
  backRight: between(BACK, RIGHT),
  frontTop: between(FRONT, TOP),
  frontBottom: between(FRONT, BOTTOM),
  backTop: between(BACK, TOP),
  backBottom: between(BACK, BOTTOM),
  leftTop: between(LEFT, TOP),
  leftBottom: between(LEFT, BOTTOM),
  rightTop: between(RIGHT, TOP),
  rightBottom: between(RIGHT, BOTTOM),
  isometric: between(FRONT, RIGHT, TOP),
  isometricFrontLeftTop: between(FRONT, LEFT, TOP),
  isometricBackRightTop: between(BACK, RIGHT, TOP),
  isometricBackLeftTop: between(BACK, LEFT, TOP),
  isometricFrontRightBottom: between(FRONT, RIGHT, BOTTOM),
  isometricFrontLeftBottom: between(FRONT, LEFT, BOTTOM),
  isometricBackRightBottom: between(BACK, RIGHT, BOTTOM),
  isometricBackLeftBottom: between(BACK, LEFT, BOTTOM),
};

/** The standard views, in the order of [`STANDARD_VIEW_DIRECTIONS`]: one side, two sides, three sides. */
// `Object.keys` forgets the keys of the record it lists.
// oxlint-disable-next-line typescript/no-unsafe-type-assertion
export const STANDARD_VIEWS = Object.keys(STANDARD_VIEW_DIRECTIONS) as readonly StandardView[];

/**
 * What is up on the screen in the two views that look along the world's z axis, where z cannot be: the back of the
 * model in the top view and its front in the bottom view, as if the front view were tipped forwards or backwards.
 */
const UP_ALONG_Z: Readonly<Partial<Record<StandardView, Vec3>>> = { top: BACK, bottom: FRONT };

/**
 * The orientation of a standard view: it looks against the view's direction of [`STANDARD_VIEW_DIRECTIONS`], with the
 * world's z axis (the normal of the Top plane) as near to up on the screen as the direction allows, also when the model
 * is seen from below. The front view thus looks along +y onto the Front plane (normal −y); a view from between two or
 * three sides shows each of them at the same angle, so `isometric` shows front, right and top alike.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * Constant.
 */
export function standardOrientation(view: StandardView): Quat {
  return lookingAlong(STANDARD_VIEW_DIRECTIONS[view], UP_ALONG_Z[view] ?? Z_AXIS);
}

/** The orientation that looks straight at the plane z = 0 of a frame from the side of its normal, its y axis up. */
export function frameOrientation(frame: Frame): Quat {
  return lookingAlong(frame.z, frame.y);
}

/**
 * The pose a plain camera state stands for, e.g. one kept across a reload: its orientation normalized and its height
 * clamped to [`MIN_HEIGHT`, `MAX_HEIGHT`]; none if a number is not finite or the orientation has length 0.
 */
export function poseOf(state: CameraState): CameraPose | null {
  const numbers = [...state.orientation, ...state.target, state.height];
  const [x, y, z, w] = state.orientation;
  if (!numbers.every(Number.isFinite) || Math.hypot(x, y, z, w) === 0) {
    return null;
  }
  return {
    orientation: normalizeQuat(state.orientation),
    target: state.target,
    height: clampHeight(state.height),
  };
}

/** The pose before anything is shown: isometric, looking at the origin. */
export const INITIAL_POSE: CameraPose = {
  orientation: standardOrientation('isometric'),
  target: ZERO,
  height: INITIAL_HEIGHT,
};
