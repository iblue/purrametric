import type { SketchPosition } from '@purrametric/store';
import type { ScreenPoint } from '@purrametric/viewer/api';
import { describe, expect, it } from 'vitest';

import { axisOfWay, type DragWay, wayAt } from './drag-way';
import { AXES, AXIS_PX, type SpaceView } from './space';

/** A view in parallel along `sight`, by where the axes x, y and z point on the screen, in pixels per millimetre. */
function seenBy(axes: readonly [ScreenPoint, ScreenPoint, ScreenPoint], sight: SketchPosition): SpaceView {
  return {
    toScreen: (p) => ({
      x: AXES.reduce<number>((sum, axis) => sum + p[axis] * axes[axis].x, 0),
      y: AXES.reduce<number>((sum, axis) => sum + p[axis] * axes[axis].y, 0),
    }),
    sight,
    onAxis: () => null,
  };
}

/** From the side and above: x to the right, y up to the right, z up. */
const FROM_THE_SIDE = seenBy(
  [
    { x: 1, y: 0 },
    { x: 0.5, y: -0.5 },
    { x: 0, y: -1 },
  ],
  [-0.4, 0.7, -0.6],
);

/** From the front and above: y and z both point up on the screen. */
const FROM_THE_FRONT = seenBy(
  [
    { x: 1, y: 0 },
    { x: 0, y: -0.5 },
    { x: 0, y: -0.87 },
  ],
  [0, 0.87, -0.5],
);

/** Where the drags begin, and the axis z, across the plane xy. */
const START: SketchPosition = [10, 20, 5];
const Z = 2 satisfies DragWay;

/** The place of the pointer `way` pixels from where a drag begins. */
function pointer([x, y]: readonly [number, number], view: SpaceView): ScreenPoint {
  const from = view.toScreen(START);
  if (!from) {
    throw new Error('the beginning is seen');
  }
  return { x: from.x + x, y: from.y + y };
}

/** The way of a drag on the plane xy whose pointer went through these places. */
function after(places: readonly (readonly [number, number])[], view = FROM_THE_SIDE, begun: DragWay = 'open'): DragWay {
  return places.reduce((way, place) => wayAt(way, START, pointer(place, view), 'xy', view, true), begun);
}

describe('the way of a drag in a 3D sketch', () => {
  it('is open near the beginning, where every axis is nearly each', () => {
    expect(after([[3, -2 * AXIS_PX + 1]])).toBe('open');
    expect(after([[AXIS_PX, AXIS_PX]])).toBe('open');
  });

  it('goes along the axis across the plane where the drag sets out along it, and back', () => {
    expect(after([[2, -20]])).toBe(Z);
    expect(after([[-2, 20]])).toBe(Z);
    // A hand that shakes stays on it.
    expect(
      after([
        [2, -20],
        [2 * AXIS_PX - 1, -60],
        [0, 0],
      ]),
    ).toBe(Z);
  });

  it('goes on the plane where the drag sets out elsewhere, or only roughly along the axis', () => {
    expect(after([[30, -10]])).toBe('plane');
    expect(after([[AXIS_PX - 1, -20]])).toBe('plane');
  });

  it('comes to the plane from the axis and stays there, however the pointer crosses the axis', () => {
    expect(
      after([
        [0, -20],
        [31, -60],
      ]),
    ).toBe('plane');
    expect(
      after([
        [30, -10],
        [0, -60],
        [0, -90],
      ]),
    ).toBe('plane');
  });

  it('never changes in a drag straight on', () => {
    for (let degrees = 0; degrees < 360; degrees += 1) {
      const [x, y] = [Math.cos((degrees * Math.PI) / 180), Math.sin((degrees * Math.PI) / 180)];
      const begun = after([[2.1 * AXIS_PX * x, 2.1 * AXIS_PX * y]]);
      for (const far of [30, 100, 300, 1000]) {
        expect(after([[far * x, far * y]], FROM_THE_SIDE, begun), `${degrees}° at ${far} px`).toBe(begun);
      }
    }
  });

  it('goes on the plane where an axis of it is seen on the one across it', () => {
    expect(after([[1, -40]], FROM_THE_FRONT)).toBe('plane');
  });

  it('is the plane without axes to follow, and where the axis lies across the plane no more', () => {
    const at = pointer([0, -60], FROM_THE_SIDE);
    expect(wayAt('open', START, at, 'xy', FROM_THE_SIDE, false)).toBe('plane');
    expect(wayAt(Z, START, at, 'xy', FROM_THE_SIDE, false)).toBe('plane');
    expect(wayAt(Z, START, at, 'yz', FROM_THE_SIDE, true)).toBe('plane');
  });

  it('is the same again for the same pointer', () => {
    for (const place of [
      [1, -3],
      [2, -20],
      [30, -10],
      [-9, -9],
    ] as const) {
      const way = after([place]);
      expect(after([place], FROM_THE_SIDE, way)).toBe(way);
    }
  });

  it('follows the axis across the plane or those in it, never both', () => {
    const [up, right] = [pointer([0, -40], FROM_THE_SIDE), pointer([40, 2], FROM_THE_SIDE)];
    expect(axisOfWay(Z, START, up, 'xy', FROM_THE_SIDE)).toBe(Z);
    expect(axisOfWay('plane', START, up, 'xy', FROM_THE_SIDE)).toBeNull();
    expect(axisOfWay('open', START, up, 'xy', FROM_THE_SIDE)).toBeNull();
    expect(axisOfWay('plane', START, right, 'xy', FROM_THE_SIDE)).toBe(0);
  });
});
