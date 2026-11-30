import type { SketchPosition } from '@purrametric/store';
import { vec3 } from '@purrametric/viewer/api';
import { describe, expect, it } from 'vitest';

import {
  across,
  dimensionPlane,
  inSectorAbout,
  type LinearGeometry,
  linearDirection,
  linearOffset,
  turnAbout,
} from './dimension-geometry';
import { inSector, rotate } from './planar';

const Z: SketchPosition = [0, 0, 1];

/** Whether two vectors are equal to the digits of a test. */
function near(a: SketchPosition, b: SketchPosition): boolean {
  return vec3.length(vec3.sub(a, b)) < 1e-12;
}

const SLANTED: LinearGeometry = { type: 'linear', a: [1, 1, 0], b: [4, 5, 0], axis: null };

describe('the geometry of a dimension', () => {
  it('measures a distance along its axis, else from a to b, and along x between coinciding points', () => {
    expect(near(linearDirection(SLANTED), [0.6, 0.8, 0])).toBe(true);
    expect(linearDirection({ ...SLANTED, axis: [0, 1, 0] })).toEqual([0, 1, 0]);
    expect(linearDirection({ ...SLANTED, b: SLANTED.a })).toEqual([1, 0, 0]);
  });

  it('puts the label of a distance in a planar sketch a quarter turn counterclockwise off it, as in the plane', () => {
    expect(near(linearOffset(SLANTED, Z), [-0.8, 0.6, 0])).toBe(true);
    const plane = dimensionPlane(SLANTED, Z);
    expect(plane.origin).toEqual(SLANTED.a);
    expect(near(vec3.cross(plane.x, plane.y), Z)).toBe(true);
  });

  it('lays a distance in space in the plane through it that faces the viewer, any one along it seen end-on', () => {
    const vertical: LinearGeometry = { type: 'linear', a: [0, 0, 0], b: [0, 0, 5], axis: [0, 0, 1] };
    const facing: SketchPosition = [0.6, -0.8, 0];
    const plane = dimensionPlane(vertical, facing);
    expect(
      near(vec3.cross(plane.x, plane.y), facing) || near(vec3.cross(plane.x, plane.y), vec3.scale(facing, -1)),
    ).toBe(true);
    const endOn = linearOffset(vertical, Z);
    expect(vec3.dot(endOn, Z)).toBeCloseTo(0);
    expect(vec3.length(endOn)).toBeCloseTo(1);
  });

  it('lays a radius and an angle across their normal', () => {
    const tilted = vec3.normalize([0, 1, 1]);
    const plane = dimensionPlane({ type: 'radial', center: [1, 2, 3], radius: 2, diameter: false, normal: tilted }, Z);
    expect(plane.origin).toEqual([1, 2, 3]);
    expect(near(vec3.cross(plane.x, plane.y), tilted)).toBe(true);
  });

  it('turns about +z as in the plane, and about any normal in its plane', () => {
    const v: SketchPosition = [0.6, 0.8, 0];
    const [x, y] = rotate([0.6, 0.8], 1.1);
    expect(near(turnAbout(v, Z, 1.1), [x, y, 0])).toBe(true);
    const n = vec3.normalize([1, 1, 1]);
    const u = across([1, 0, 0], n);
    const turned = turnAbout(vec3.normalize(u), n, Math.PI / 2);
    expect(vec3.dot(turned, n)).toBeCloseTo(0);
    expect(vec3.dot(turned, vec3.normalize(u))).toBeCloseTo(0);
  });

  it('finds a direction in a sector about +z as the plane does, and about any normal by its part across it', () => {
    for (const sweep of [Math.PI / 3, -Math.PI / 2]) {
      for (const angle of [0.2, 1, -0.4, -1.2, 2.5]) {
        const [x, y] = rotate([1, 0], angle);
        expect(inSectorAbout([x, y, 0], [1, 0, 0], sweep, Z)).toBe(inSector([x, y], [1, 0], sweep));
      }
    }
    const n = vec3.normalize([0, -1, 1]);
    // Above the plane across n, in the direction of its quarter turn: inside a sector of more than a quarter.
    const quarter = turnAbout([1, 0, 0], n, Math.PI / 2);
    expect(inSectorAbout(vec3.addScaled(quarter, n, 5), [1, 0, 0], 2, n)).toBe(true);
    expect(inSectorAbout(vec3.addScaled(quarter, n, 5), [1, 0, 0], 1, n)).toBe(false);
  });
});
