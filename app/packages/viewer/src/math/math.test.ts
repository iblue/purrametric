import { describe, expect, it } from 'vitest';

import { near } from '../testing/matchers';
import type { Vec3 } from '../api';
import {
  boundsCenter,
  boundsCorners,
  boundsDiagonal,
  boundsExtent,
  boundsReach,
  BoundsBuilder,
  placedBounds,
  pointsBounds,
} from './bounds';
import { frameToWorld, worldToFrame } from './frame';
import { fromColumns, multiply, rotationBlock, transformPoint } from './mat4';
import { fromAxisAngle, fromBasis, lookingAlong, multiply as multiplyQuat, rotate, slerp } from './quat';
import type { Ray } from './ray';
import { facesAway, hitSlack, pointOnRay, rayEntersBox, rayHitsBox, rayLine, rayPlane, rayTriangle } from './ray';
import { cross, dot, length, normalize, perpendicular, pointAt, X_AXIS, Y_AXIS, Z_AXIS } from './vec3';

const PRECISION = 9;

/** The ray straight down from a point. */
const downFrom = (origin: Vec3): Ray => ({ origin, direction: [0, 0, -1] });

describe('vec3', () => {
  it('finds a unit vector perpendicular to any unit vector, also along the y axis', () => {
    for (const a of [X_AXIS, Y_AXIS, Z_AXIS, normalize([1, 2, 3]), normalize([0.1, -1, 0.05])]) {
      const p = perpendicular(a);
      expect(length(p)).toBeCloseTo(1, PRECISION);
      expect(dot(p, a)).toBeCloseTo(0, PRECISION);
      expect(perpendicular(a)).toEqual(p);
    }
  });

  it('computes cross and dot products', () => {
    expect(cross(X_AXIS, Y_AXIS)).toEqual(near(Z_AXIS, PRECISION));
    expect(dot([1, 2, 3], [4, 5, 6])).toBe(32);
    expect(length(normalize([3, 4, 12]))).toBeCloseTo(1, PRECISION);
  });

  it('reads a point of a packed array and rejects one outside', () => {
    expect(pointAt([0, 0, 0, 1, 2, 3], 1)).toEqual(near([1, 2, 3], PRECISION));
    expect(() => pointAt([0, 0, 0], 1)).toThrow('index 3');
  });
});

describe('quat', () => {
  it('rotates by an angle about an axis, counterclockwise seen from its tip', () => {
    expect(rotate(fromAxisAngle(Z_AXIS, Math.PI / 2), X_AXIS)).toEqual(near(Y_AXIS, PRECISION));
  });

  it('composes rotations: a after b', () => {
    const a = fromAxisAngle(Z_AXIS, Math.PI / 2);
    const b = fromAxisAngle(X_AXIS, Math.PI / 2);
    expect(rotate(multiplyQuat(a, b), Y_AXIS)).toEqual(near(rotate(a, rotate(b, Y_AXIS)), PRECISION));
  });

  it('builds the rotation that maps the axes to a basis', () => {
    for (const q of [fromAxisAngle([1, 2, 3], 0.7), fromAxisAngle([0, 0, 1], Math.PI), fromAxisAngle([1, 0, 0], 3)]) {
      const back = fromBasis(rotate(q, X_AXIS), rotate(q, Y_AXIS), rotate(q, Z_AXIS));
      expect(rotate(back, [0.3, -0.5, 0.8])).toEqual(near(rotate(q, [0.3, -0.5, 0.8]), PRECISION));
    }
  });

  it('looks along a direction with up as vertical as possible', () => {
    const q = lookingAlong([0, -1, 0], [0, 0.2, 1]);
    expect(rotate(q, Z_AXIS)).toEqual(near([0, -1, 0], PRECISION));
    expect(rotate(q, Y_AXIS)).toEqual(near(Z_AXIS, PRECISION));
    expect(rotate(q, X_AXIS)).toEqual(near(X_AXIS, PRECISION));
  });

  it('interpolates on the shortest arc and hits both ends', () => {
    const a = fromAxisAngle(Z_AXIS, 0);
    const b = fromAxisAngle(Z_AXIS, Math.PI / 2);
    expect(rotate(slerp(a, b, 0), X_AXIS)).toEqual(near(X_AXIS, PRECISION));
    expect(rotate(slerp(a, b, 1), X_AXIS)).toEqual(near(Y_AXIS, PRECISION));
    expect(rotate(slerp(a, b, 1 / 2), X_AXIS)).toEqual(near(normalize([1, 1, 0]), PRECISION));
    // −b is the same rotation; the path must not go the long way round.
    const minusB = [-b[0], -b[1], -b[2], -b[3]] as const;
    expect(rotate(slerp(a, minusB, 1 / 2), X_AXIS)).toEqual(near(normalize([1, 1, 0]), PRECISION));
  });

  it('interpolates nearly equal orientations linearly like the spherical path', () => {
    const a = fromAxisAngle(Z_AXIS, 0);
    const b = fromAxisAngle(Z_AXIS, 0.01);
    expect(rotate(slerp(a, b, 1 / 2), X_AXIS)).toEqual(near([Math.cos(0.005), Math.sin(0.005), 0], PRECISION));
  });
});

describe('mat4', () => {
  it('multiplies and transforms points column-major', () => {
    const translate = fromColumns(X_AXIS, Y_AXIS, Z_AXIS, [1, 2, 3]);
    const scaleTwo = fromColumns([2, 0, 0], [0, 2, 0], [0, 0, 2], [0, 0, 0]);
    expect(transformPoint(multiply(translate, scaleTwo), [1, 1, 1])).toEqual(near([3, 4, 5], PRECISION));
    expect(transformPoint(multiply(scaleTwo, translate), [1, 1, 1])).toEqual(near([4, 6, 8], PRECISION));
    expect(Array.from(rotationBlock(scaleTwo))).toEqual([2, 0, 0, 0, 2, 0, 0, 0, 2]);
  });
});

describe('frame', () => {
  const frame = { origin: [1, 2, 3], x: [0, 1, 0], y: [0, 0, 1], z: [1, 0, 0] } as const;

  it('maps between frame and world coordinates', () => {
    expect(frameToWorld(frame, [1, 2, 3])).toEqual(near([4, 3, 5], PRECISION));
    expect(worldToFrame(frame, frameToWorld(frame, [-1, 0.5, 2]))).toEqual(near([-1, 0.5, 2], PRECISION));
  });
});

describe('bounds', () => {
  it('reach over a part of a direction, also against an axis and between the axes', () => {
    const box = { min: [-1, 0, 2], max: [3, 4, 5] } as const;
    expect(boundsExtent(box, [1, 0, 0])).toEqual({ min: -1, max: 3 });
    expect(boundsExtent(box, [0, 0, -1])).toEqual({ min: -5, max: -2 });
    const extent = boundsExtent(box, [Math.SQRT1_2, Math.SQRT1_2, 0]);
    expect(extent.min).toBeCloseTo(-Math.SQRT1_2, PRECISION);
    expect(extent.max).toBeCloseTo(7 * Math.SQRT1_2, PRECISION);
  });

  it('are found around packed points, none without a point', () => {
    expect(pointsBounds([new Float32Array([1, 2, 3, -1, 5, 0]), [4, 0, 0]])).toEqual({
      min: [-1, 0, 0],
      max: [4, 5, 3],
    });
    expect(pointsBounds([])).toBeNull();
    expect(pointsBounds([new Float32Array()])).toBeNull();
  });

  it('are found around boxes at their poses, none without a box', () => {
    const box = { min: [0, 0, 0], max: [1, 2, 3] } as const;
    const world = { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] } as const;
    // A quarter turn about z, moved along x.
    const turned = { origin: [10, 0, 0], x: [0, 1, 0], y: [-1, 0, 0], z: [0, 0, 1] } as const;
    expect(placedBounds([[box, turned]])).toEqual({ min: [8, 0, 0], max: [10, 1, 3] });
    expect(
      placedBounds([
        [box, world],
        [box, turned],
      ]),
    ).toEqual({ min: [0, 0, 0], max: [10, 2, 3] });
    expect(placedBounds([])).toBeNull();
  });

  it('collects points and measures the box', () => {
    const builder = new BoundsBuilder();
    expect(builder.build()).toBeNull();
    builder.addPoints([1, 2, 3, -1, 0, 5]);
    builder.addBounds(null);
    const bounds = builder.build();
    expect(bounds).toEqual({ min: [-1, 0, 3], max: [1, 2, 5] });
    if (bounds === null) {
      return;
    }
    expect(boundsCenter(bounds)).toEqual(near([0, 1, 4], PRECISION));
    expect(boundsDiagonal(bounds)).toBeCloseTo(Math.sqrt(12), PRECISION);
    expect(boundsCorners(bounds)).toHaveLength(8);
    expect(boundsReach(bounds)).toBe(5);
  });
});

/** A ray straight down onto the plane z = 0 from height 5. */
function down(x: number, y: number): { origin: Vec3; direction: Vec3 } {
  return { origin: [x, y, 5], direction: [0, 0, -1] };
}

describe('ray', () => {
  const triangle = [0, 0, 0, 1, 0, 0, 0, 1, 0];

  it('hits a triangle from either side and gives the distance', () => {
    expect(rayTriangle(down(0.2, 0.2), triangle, 0, 1, 2)).toBeCloseTo(5, PRECISION);
    expect(rayTriangle({ origin: [0.2, 0.2, -2], direction: [0, 0, 1] }, triangle, 0, 1, 2)).toBeCloseTo(2, PRECISION);
  });

  it('misses outside the triangle, behind the origin and edge on', () => {
    expect(rayTriangle(down(0.8, 0.8), triangle, 0, 1, 2)).toBeNull();
    expect(rayTriangle({ origin: [0.2, 0.2, 5], direction: [0, 0, 1] }, triangle, 0, 1, 2)).toBeNull();
    expect(rayTriangle({ origin: [-1, 0.2, 0], direction: [1, 0, 0] }, triangle, 0, 1, 2)).toBeNull();
  });

  it('tells whether the ray meets the back of a triangle, by the order of its corners', () => {
    // Counter-clockwise seen from above: its front faces up, a ray from above meets its front.
    expect(facesAway(down(0.2, 0.2), triangle, 0, 1, 2)).toBe(false);
    expect(facesAway(down(0.2, 0.2), triangle, 0, 2, 1)).toBe(true);
    expect(facesAway({ origin: [0.2, 0.2, -2], direction: [0, 0, 1] }, triangle, 0, 1, 2)).toBe(true);
  });

  it('hits a side two triangles share in at least one of them', () => {
    const square = [0, 0, 0, 1, 0, 0, 1, 1, 0, 0, 1, 0];
    const ray = down(0.5, 0.5);
    const hits = [rayTriangle(ray, square, 0, 1, 2), rayTriangle(ray, square, 0, 2, 3)].filter((t) => t !== null);
    expect(hits.length).toBeGreaterThan(0);
  });

  it('meets a plane, or not when parallel', () => {
    const ray = down(1, 2);
    const t = rayPlane(ray, [0, 0, 1], Z_AXIS);
    expect(t).toBeCloseTo(4, PRECISION);
    expect(pointOnRay(ray, t ?? 0)).toEqual(near([1, 2, 1], PRECISION));
    expect(rayPlane(ray, [0, 0, 0], X_AXIS)).toBeNull();
  });

  it('finds the point of a line nearest it, or none along it', () => {
    // A ray straight down through (1, 2): the line along x through (0, 2, -3) passes under it at x = 1.
    const ray = down(1, 2);
    expect(rayLine(ray, [0, 2, -3], X_AXIS)).toBeCloseTo(1, PRECISION);
    // Skew: the line along y at x = 4 is nearest the ray where y is that of the ray.
    expect(rayLine(ray, [4, -1, 0], Y_AXIS)).toBeCloseTo(3, PRECISION);
    expect(rayLine(ray, [0, 0, 0], Z_AXIS)).toBeNull();
  });

  it('enters a packed box where its side is, behind the start of a ray inside it, and never one it misses', () => {
    // Two boxes, lower and upper corner each: the second is the unit cube.
    const boxes = Float32Array.from([8, 8, 8, 9, 9, 9, 0, 0, 0, 1, 1, 1]);
    const enters = (ray: Ray, margin = 0) => rayEntersBox(ray, boxes, 6, boxes, 9, margin);
    expect(enters(downFrom([0.5, 0.5, 5]))).toBe(4);
    expect(enters(downFrom([0.5, 0.5, 5]), 1)).toBe(3);
    expect(enters(downFrom([0.5, 0.5, 0.25]))).toBe(-0.75);
    expect(enters(downFrom([1.5, 0.5, 5]))).toBe(Infinity);
    expect(enters(downFrom([0.5, 0.5, -5]))).toBe(Infinity);
  });

  it('hits a triangle beyond its side by the slack for its size, and not by more', () => {
    const size = 1e6;
    const corners = [0, 0, 0, size, 0, 0, 0, size, 0];
    const beside = (y: number) => rayTriangle({ origin: [size / 4, y, 1], direction: [0, 0, -1] }, corners, 0, 1, 2);
    expect(beside(-hitSlack(size) / 4)).toBeCloseTo(1, PRECISION);
    expect(beside(-2 * hitSlack(size))).toBeNull();
  });

  it('passes through a box, with a margin, or misses it', () => {
    const box = { min: [0, 0, 0] as Vec3, max: [1, 1, 1] as Vec3 };
    expect(rayHitsBox(down(0.5, 0.5), box, 0)).toBe(true);
    expect(rayHitsBox(down(1.5, 0.5), box, 0)).toBe(false);
    expect(rayHitsBox(down(1.5, 0.5), box, 1)).toBe(true);
    expect(rayHitsBox({ origin: [0.5, 0.5, -5], direction: [0, 0, -1] }, box, 0)).toBe(false);
    expect(rayHitsBox({ origin: [0.5, 0.5, 0.5], direction: [1, 0, 0] }, box, 0)).toBe(true);
  });
});
