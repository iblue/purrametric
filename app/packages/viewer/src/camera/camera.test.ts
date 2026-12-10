import { describe, expect, it } from 'vitest';

import { near } from '../testing/matchers';
import type { StandardView, Vec3 } from '../api';
import { type Frame, frameToWorld } from '../math/frame';
import { transformPoint } from '../math/mat4';
import { rotate } from '../math/quat';
import { pointOnRay } from '../math/ray';
import { addScaled, cross, dot, length, scale, sub, X_AXIS, Y_AXIS, Z_AXIS } from '../math/vec3';
import { ViewerBug } from '../bug';
import { CameraAnimation, TRANSITION_MILLISECONDS } from './camera-animation';
import type { CameraPose, Viewport } from './camera';
import {
  cameraBasis,
  depthReach,
  FIT_MARGIN,
  fitPose,
  frameOrientation,
  INITIAL_HEIGHT,
  INITIAL_POSE,
  MAX_HEIGHT,
  MIN_HEIGHT,
  orbit,
  pan,
  pixelSize,
  poseOf,
  ScreenProjection,
  screenRay,
  STANDARD_VIEW_DIRECTIONS,
  STANDARD_VIEWS,
  standardOrientation,
  viewProjectionMatrix,
  zoomAt,
} from './camera';

const PRECISION = 6;
const VIEWPORT: Viewport = { width: 800, height: 600 };
const POSE: CameraPose = { orientation: standardOrientation('isometric'), target: [10, -5, 3], height: 120 };

/** How many sides of the model a direction of view shows: its components that are not 0. */
function sides(direction: Vec3): number {
  return direction.filter((component) => component !== 0).length;
}

describe('standard views', () => {
  const cases: readonly [StandardView, Vec3, Vec3][] = [
    ['front', [0, -1, 0], Z_AXIS],
    ['back', Y_AXIS, Z_AXIS],
    ['left', [-1, 0, 0], Z_AXIS],
    ['right', X_AXIS, Z_AXIS],
    ['top', Z_AXIS, Y_AXIS],
    ['bottom', [0, 0, -1], [0, -1, 0]],
  ];

  it.each(cases)('%s looks along the opposite of its back direction with its up direction up', (view, back, up) => {
    const basis = cameraBasis({ ...INITIAL_POSE, orientation: standardOrientation(view) });
    expect(basis.back).toEqual(near(back, PRECISION));
    expect(basis.up).toEqual(near(up, PRECISION));
  });

  it('isometric sees front, right and top equally, with z up on screen', () => {
    const basis = cameraBasis(INITIAL_POSE);
    const third = 1 / Math.sqrt(3);
    expect(basis.back).toEqual(near([third, -third, third], PRECISION));
    expect(dot(basis.up, Z_AXIS)).toBeGreaterThan(0);
    expect(dot(basis.right, Y_AXIS)).toBeCloseTo(dot(basis.right, X_AXIS), PRECISION);
  });

  it('names every direction with components −1, 0 or 1 once: 6 to one side, 12 between two, 8 between three', () => {
    const directions = STANDARD_VIEWS.map((view) => STANDARD_VIEW_DIRECTIONS[view]);
    expect(new Set(directions.map((direction) => direction.join())).size).toBe(3 ** 3 - 1);
    expect(directions.every((direction) => direction.every((component) => Math.abs(component) <= 1))).toBe(true);
    expect(directions.filter((direction) => sides(direction) === 1)).toHaveLength(2 * 3);
    expect(directions.filter((direction) => sides(direction) === 2)).toHaveLength(12);
    expect(directions.filter((direction) => sides(direction) === 3)).toHaveLength(2 ** 3);
  });

  it.each(STANDARD_VIEWS)(
    '%s looks against its direction, without a reflection, z as near to up as it can be',
    (view) => {
      const direction = STANDARD_VIEW_DIRECTIONS[view];
      const orientation = standardOrientation(view);
      const { back, up, right } = cameraBasis({ ...INITIAL_POSE, orientation });
      expect(Math.hypot(...orientation)).toBeCloseTo(1, PRECISION);
      expect(back).toEqual(near(scale(direction, 1 / length(direction)), PRECISION));
      expect(cross(right, up)).toEqual(near(back, PRECISION));
      expect(dot(right, Z_AXIS)).toBeCloseTo(0, PRECISION);
      // Along the z axis nothing of z is left to be up; everywhere else it points up on the screen.
      const alongZ = direction[0] === 0 && direction[1] === 0;
      expect(dot(up, Z_AXIS)).toBeCloseTo(
        alongZ ? 0 : Math.hypot(direction[0], direction[1]) / length(direction),
        PRECISION,
      );
      // Every side the view shows is seen at the same angle.
      const shown = [X_AXIS, Y_AXIS, Z_AXIS].filter((_, axis) => direction[axis] !== 0);
      for (const axis of shown) {
        expect(Math.abs(dot(axis, back))).toBeCloseTo(1 / Math.sqrt(shown.length), PRECISION);
      }
    },
  );

  it('shows the three world axes equally long in the isometric views', () => {
    const isometric = STANDARD_VIEWS.filter((view) => STANDARD_VIEW_DIRECTIONS[view].every((c) => c !== 0));
    expect(isometric).toHaveLength(2 ** 3);
    for (const view of isometric) {
      const { up, right } = cameraBasis({ ...INITIAL_POSE, orientation: standardOrientation(view) });
      for (const axis of [X_AXIS, Y_AXIS, Z_AXIS]) {
        expect(Math.hypot(dot(axis, right), dot(axis, up))).toBeCloseTo(Math.sqrt(2 / 3), PRECISION);
      }
    }
  });

  it('looks at a frame from the side of its normal, its y axis up', () => {
    const basis = cameraBasis({
      ...INITIAL_POSE,
      orientation: frameOrientation({ origin: [0, 0, 0], x: X_AXIS, y: Z_AXIS, z: [0, -1, 0] }),
    });
    expect(basis.back).toEqual(near([0, -1, 0], PRECISION));
    expect(basis.up).toEqual(near(Z_AXIS, PRECISION));
    expect(basis.right).toEqual(near(X_AXIS, PRECISION));
  });
});

describe('projection', () => {
  it('puts the target in the middle of the screen and the up direction upwards', () => {
    const projection = new ScreenProjection(POSE, VIEWPORT);
    expect(projection.point(POSE.target)).toEqual({ x: 400, y: 300 });
    const { up, right } = cameraBasis(POSE);
    const above = projection.point(addScaled(POSE.target, up, 10));
    expect(above.y).toBeCloseTo(300 - 10 / pixelSize(POSE, VIEWPORT), PRECISION);
    const besides = projection.point(addScaled(POSE.target, right, 10));
    expect(besides.x).toBeCloseTo(400 + 10 / pixelSize(POSE, VIEWPORT), PRECISION);
  });

  it('projects the points of a frame, mirrored or not, as their world points', () => {
    const turned: Frame = { origin: [4, -2, 9], x: [0, 1, 0], y: [-1, 0, 0], z: [0, 0, 1] };
    const mirrored: Frame = { ...turned, z: [0, 0, -1] };
    const world = new ScreenProjection(POSE, VIEWPORT);
    for (const frame of [turned, mirrored]) {
      const local = new ScreenProjection(POSE, VIEWPORT, frame);
      const q: Vec3 = [3, 7, -2];
      const p = frameToWorld(frame, q);
      expect(local.x(...q)).toBeCloseTo(world.x(...p), PRECISION);
      expect(local.y(...q)).toBeCloseTo(world.y(...p), PRECISION);
      expect(local.depth(...q)).toBeCloseTo(world.depth(...p), PRECISION);
    }
  });

  it('agrees with the view-projection matrix in clip coordinates', () => {
    const reach = depthReach(POSE, null);
    const matrix = viewProjectionMatrix(POSE, VIEWPORT, reach);
    const projection = new ScreenProjection(POSE, VIEWPORT);
    const p: Vec3 = [3, 7, -2];
    const clip = transformPoint(matrix, p);
    const s = projection.point(p);
    expect(((clip[0] + 1) / 2) * VIEWPORT.width).toBeCloseTo(s.x, 3);
    expect(((1 - clip[1]) / 2) * VIEWPORT.height).toBeCloseTo(s.y, 3);
    expect(clip[2]).toBeCloseTo(-projection.depth(...p) / reach, PRECISION);
  });

  it('casts rays from the near plane that pass through the projected point', () => {
    const reach = depthReach(POSE, null);
    const projection = new ScreenProjection(POSE, VIEWPORT);
    const p: Vec3 = [1, 2, 3];
    const ray = screenRay(POSE, VIEWPORT, reach, projection.point(p));
    expect(projection.depth(...ray.origin)).toBeCloseTo(reach, PRECISION);
    const t = dot(sub(p, ray.origin), ray.direction);
    expect(pointOnRay(ray, t)).toEqual(near(p, PRECISION));
  });

  it('reaches deep enough for the scene and for the region around the origin', () => {
    const small = { min: [0, 0, 0] as Vec3, max: [1, 1, 1] as Vec3 };
    expect(depthReach(INITIAL_POSE, small)).toBeGreaterThan(10);
    const far = { ...INITIAL_POSE, target: [5000, 0, 0] as Vec3 };
    expect(depthReach(far, small)).toBeGreaterThan(10000);
  });
});

describe('navigation steps', () => {
  it('orbits about the pivot, keeping the target at its distance', () => {
    const pivot: Vec3 = [0, 0, 0];
    const turned = orbit(POSE, 40, -25, pivot);
    expect(length(sub(turned.target, pivot))).toBeCloseTo(length(sub(POSE.target, pivot)), PRECISION);
    expect(turned.height).toBe(POSE.height);
    const q = turned.orientation;
    expect(Math.hypot(...q)).toBeCloseTo(1, PRECISION);
  });

  it('orbits horizontal movement about the screen vertical', () => {
    const before = cameraBasis(POSE);
    const after = cameraBasis(orbit(POSE, 50, 0, POSE.target));
    expect(after.up).toEqual(near(before.up, PRECISION));
  });

  it('pans so that the model follows the pointer', () => {
    const p: Vec3 = [4, 4, 4];
    const before = new ScreenProjection(POSE, VIEWPORT).point(p);
    const moved = pan(POSE, VIEWPORT, 30, -20);
    const after = new ScreenProjection(moved, VIEWPORT).point(p);
    expect(after.x - before.x).toBeCloseTo(30, PRECISION);
    expect(after.y - before.y).toBeCloseTo(-20, PRECISION);
  });

  it('zooms about the pointer: the point under it stays', () => {
    const at = { x: 610, y: 120 };
    const reach = depthReach(POSE, null);
    const ray = screenRay(POSE, VIEWPORT, reach, at);
    const p = pointOnRay(ray, reach + 17);
    const zoomed = zoomAt(POSE, VIEWPORT, at, 0.5);
    expect(zoomed.height).toBeCloseTo(60, PRECISION);
    const s = new ScreenProjection(zoomed, VIEWPORT).point(p);
    expect(s.x).toBeCloseTo(at.x, 4);
    expect(s.y).toBeCloseTo(at.y, 4);
  });

  it('keeps the height within its limits and the point under the pointer there too', () => {
    const at = { x: 100, y: 500 };
    expect(zoomAt({ ...POSE, height: MAX_HEIGHT / 2 }, VIEWPORT, at, 1e6).height).toBe(MAX_HEIGHT);
    const close = { ...POSE, height: MIN_HEIGHT * 2 };
    const limited = zoomAt(close, VIEWPORT, at, 1e-6);
    expect(limited.height).toBe(MIN_HEIGHT);
    expect(screenRay(limited, VIEWPORT, 1, at).origin).toEqual(
      near(screenRay(close, VIEWPORT, 1, at).origin, PRECISION),
    );
  });

  it('fits points centred with a margin', () => {
    const orientation = standardOrientation('front');
    const points: Vec3[] = [
      [0, 0, 0],
      [100, 0, 50],
    ];
    const fitted = fitPose(orientation, points, VIEWPORT);
    expect(fitted.target).toEqual(near([50, 0, 25], PRECISION));
    // 100 wide on a 4:3 view: the width decides.
    expect(fitted.height).toBeCloseTo((100 / (800 / 600)) * FIT_MARGIN, PRECISION);
    const s = new ScreenProjection(fitted, VIEWPORT);
    for (const p of points) {
      const q = s.point(p);
      expect(q.x).toBeGreaterThanOrEqual(0);
      expect(q.x).toBeLessThanOrEqual(VIEWPORT.width);
    }
  });

  it('fits nothing to the initial view', () => {
    const fitted = fitPose(standardOrientation('top'), [], VIEWPORT);
    expect(fitted.height).toBe(INITIAL_HEIGHT);
    expect(fitted.target).toEqual(near([0, 0, 0], PRECISION));
  });
});

describe('camera animation', () => {
  const to: CameraPose = { orientation: standardOrientation('top'), target: [10, 0, 0], height: 50 };
  const animation = new CameraAnimation(INITIAL_POSE, to, 1000);

  it('starts at the start pose and ends at the end pose', () => {
    expect(animation.poseAt(900)).toEqual(animation.poseAt(1000));
    expect(animation.poseAt(1000).target).toEqual(near(INITIAL_POSE.target, PRECISION));
    const end = animation.poseAt(1000 + TRANSITION_MILLISECONDS);
    expect(end.target).toEqual(near(to.target, PRECISION));
    expect(end.height).toBeCloseTo(to.height, PRECISION);
    expect(rotate(end.orientation, Z_AXIS)).toEqual(near(rotate(to.orientation, Z_AXIS), PRECISION));
    expect(animation.isDone(1000 + TRANSITION_MILLISECONDS - 1)).toBe(false);
    expect(animation.isDone(1000 + TRANSITION_MILLISECONDS)).toBe(true);
  });

  it('rejects a duration that is not positive', () => {
    expect(() => new CameraAnimation(INITIAL_POSE, to, 1000, 0)).toThrow(ViewerBug);
  });

  it('moves monotonically and symmetrically in time', () => {
    let last = INITIAL_POSE.height;
    for (let t = 0; t <= TRANSITION_MILLISECONDS; t += TRANSITION_MILLISECONDS / 10) {
      const h = animation.poseAt(1000 + t).height;
      expect(h).toBeLessThanOrEqual(last);
      last = h;
    }
    const middle = animation.poseAt(1000 + TRANSITION_MILLISECONDS / 2).height;
    expect(middle).toBeCloseTo((INITIAL_POSE.height + to.height) / 2, PRECISION);
  });
});

describe('poseOf', () => {
  it('takes a camera state as it was given, its orientation normalized and its height in range', () => {
    const pose = poseOf({ orientation: [0, 0, 0, 2], target: [1, 2, 3], height: 50 });
    expect(pose).toEqual({ orientation: [0, 0, 0, 1], target: [1, 2, 3], height: 50 });
    expect(poseOf({ orientation: [0, 0, 0, 1], target: [0, 0, 0], height: 1e9 })?.height).toBe(MAX_HEIGHT);
    expect(poseOf({ orientation: [0, 0, 0, 1], target: [0, 0, 0], height: 0 })?.height).toBe(MIN_HEIGHT);
  });

  it('refuses what is no camera', () => {
    expect(poseOf({ orientation: [0, 0, 0, 0], target: [0, 0, 0], height: 1 })).toBeNull();
    expect(poseOf({ orientation: [0, 0, 0, 1], target: [Number.NaN, 0, 0], height: 1 })).toBeNull();
    expect(poseOf({ orientation: [0, 0, 0, 1], target: [0, 0, 0], height: Number.POSITIVE_INFINITY })).toBeNull();
  });
});
