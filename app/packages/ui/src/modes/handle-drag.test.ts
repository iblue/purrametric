// The reading of a drag of a handle as a motion, seen from above at one pixel per millimetre: what every handle makes of
// the way of the pointer, and the one number of the motion that can be typed.
import { describe, expect, it } from 'vitest';

import {
  type DraggedMotion,
  draggedMotion,
  type HandleDrag,
  type HandleView,
  isStill,
  numberOfMotion,
  withNumber,
} from './handle-drag';
import { type Handle, MIN_SCALE, WORLD_FRAME_AXES } from './manipulator';

/** The view from above, one pixel per millimetre: the world's x to the right, its y up the screen, z toward the eye. */
const FROM_ABOVE: HandleView = {
  project: (point) => ({ x: point[0], y: 0 - point[1] }),
  viewDirection: () => [0, 0, -1],
};

/** A drag of `handle` at (10, 20, 5) in the axes of the world, grabbed at `grab`. */
function dragOf(handle: Handle, grab: { x: number; y: number }): HandleDrag {
  return { handle, frame: { origin: [10, 20, 5], axes: WORLD_FRAME_AXES }, grab, last: grab, turn: 0 };
}

describe('a drag of a handle', () => {
  const at = { x: 10, y: -20 };

  it('shifts along the axis of an arrow by the travel of the pointer along it', () => {
    const drag = dragOf({ kind: 'move', axis: 0 }, { x: 40, y: -20 });
    const { motion } = draggedMotion(FROM_ABOVE, drag, { x: 47, y: -31 });
    expect(motion).toEqual({ kind: 'shift', shift: [7, 0, 0] });
  });

  it('shifts in the plane of a square, in the coordinates of the frame also where the frame is turned', () => {
    const drag = dragOf({ kind: 'plane', axes: [0, 1] }, { x: 20, y: -30 });
    expect(draggedMotion(FROM_ABOVE, drag, { x: 23, y: -34 }).motion).toEqual({ kind: 'shift', shift: [3, 4, 0] });
    // A frame turned a quarter about z: its x is the world's y. The pointer going up the screen travels along x.
    const turned: HandleDrag = {
      ...drag,
      frame: {
        origin: [10, 20, 5],
        axes: [
          [0, 1, 0],
          [-1, 0, 0],
          [0, 0, 1],
        ],
      },
    };
    const { motion } = draggedMotion(FROM_ABOVE, turned, { x: 20, y: -36 });
    expect(motion?.kind).toBe('shift');
    const shift = motion?.kind === 'shift' ? motion.shift : [NaN, NaN, NaN];
    expect(shift[0]).toBeCloseTo(6);
    expect(shift[1]).toBeCloseTo(0);
    expect(shift[2]).toBeCloseTo(0);
  });

  it('turns about the axis of an arc, step by step past a half turn, the other way about an axis that points away', () => {
    let drag = dragOf({ kind: 'turn', axis: 2 }, { x: 40, y: -20 });
    let angle = 0;
    // Three quarter turns counter-clockwise as the eye sees them: right, up, left, down.
    for (const to of [
      { x: 10, y: -50 },
      { x: -20, y: -20 },
      { x: 10, y: 10 },
    ]) {
      const step = draggedMotion(FROM_ABOVE, drag, to);
      drag = step.drag;
      angle = step.motion?.kind === 'turn' ? step.motion.angle : NaN;
      expect(step.motion?.kind === 'turn' && step.motion.axis).toBe(2);
    }
    expect(angle).toBeCloseTo(1.5 * Math.PI);
    const below: HandleView = { ...FROM_ABOVE, viewDirection: () => [0, 0, 1] };
    const away = draggedMotion(below, dragOf({ kind: 'turn', axis: 2 }, { x: 40, y: -20 }), { x: 10, y: -50 });
    expect(away.motion?.kind === 'turn' ? away.motion.angle : NaN).toBeCloseTo(-Math.PI / 2);
  });

  it('scales by the ratio of the distances of the pointer from the centre, and not when grabbed at the centre', () => {
    const drag = dragOf({ kind: 'scaleAll' }, { x: 20, y: -20 });
    expect(draggedMotion(FROM_ABOVE, drag, { x: 10, y: -45 }).motion).toEqual({
      kind: 'scale',
      axis: null,
      factor: 2.5,
    });
    expect(draggedMotion(FROM_ABOVE, dragOf({ kind: 'scaleAll' }, at), { x: 30, y: -20 }).motion).toBeNull();
  });

  it('scales along one axis by the way along it, down to the least factor, which is 0 where the axis flattens', () => {
    const drag = dragOf({ kind: 'scale', axis: 0 }, { x: 40, y: -20 });
    expect(draggedMotion(FROM_ABOVE, drag, { x: 55, y: -70 }).motion).toEqual({ kind: 'scale', axis: 0, factor: 1.5 });
    const beyond = { x: -10, y: -20 };
    expect(draggedMotion(FROM_ABOVE, drag, beyond).motion).toEqual({ kind: 'scale', axis: 0, factor: MIN_SCALE });
    expect(draggedMotion(FROM_ABOVE, drag, beyond, 0).motion).toEqual({ kind: 'scale', axis: 0, factor: 0 });
  });

  it('gives no motion where the centre is not seen', () => {
    const blind: HandleView = { ...FROM_ABOVE, project: () => null };
    for (const handle of [
      { kind: 'turn', axis: 2 },
      { kind: 'scaleAll' },
      { kind: 'scale', axis: 1 },
      { kind: 'move', axis: 0 },
    ] as const) {
      expect(draggedMotion(blind, dragOf(handle, { x: 40, y: -20 }), { x: 50, y: -30 }).motion).toBeNull();
    }
  });
});

describe('the number of a motion', () => {
  const arrow: Handle = { kind: 'move', axis: 1 };
  const square: Handle = { kind: 'plane', axes: [0, 1] };
  const arc: Handle = { kind: 'turn', axis: 2 };
  const box: Handle = { kind: 'scale', axis: 0 };

  it('is the way along an arrow, the size of a way in a plane, the angle or the factor', () => {
    const cases: readonly (readonly [Handle, DraggedMotion, object])[] = [
      [arrow, { kind: 'shift', shift: [0, -3, 0] }, { unit: 'length', range: 'any', value: -3 }],
      [square, { kind: 'shift', shift: [3, 4, 0] }, { unit: 'length', range: 'nonNegative', value: 5 }],
      [arc, { kind: 'turn', axis: 2, angle: 0.5 }, { unit: 'angle', range: 'any', value: 0.5 }],
      [box, { kind: 'scale', axis: 0, factor: 2 }, { unit: 'factor', range: 'positive', value: 2 }],
    ];
    for (const [handle, motion, number] of cases) {
      expect(numberOfMotion(handle, motion, false)).toMatchObject(number);
    }
    // Zero can be typed for one axis that flattens, not for all of them.
    expect(numberOfMotion(box, { kind: 'scale', axis: 0, factor: 2 }, true).range).toBe('nonNegative');
    expect(numberOfMotion({ kind: 'scaleAll' }, { kind: 'scale', axis: null, factor: 2 }, true).range).toBe('positive');
  });

  it('typed anew makes the same motion of another size', () => {
    expect(withNumber(arrow, { kind: 'shift', shift: [0, -3, 0] }, 7)).toEqual({ kind: 'shift', shift: [0, 7, 0] });
    expect(withNumber(square, { kind: 'shift', shift: [3, 4, 0] }, 10)).toEqual({ kind: 'shift', shift: [6, 8, 0] });
    expect(withNumber(square, { kind: 'shift', shift: [0, 0, 0] }, 10)).toEqual({ kind: 'shift', shift: [0, 0, 0] });
    expect(withNumber(arc, { kind: 'turn', axis: 2, angle: 0.5 }, 1)).toEqual({ kind: 'turn', axis: 2, angle: 1 });
    expect(withNumber(box, { kind: 'scale', axis: 0, factor: 2 }, 0)).toEqual({ kind: 'scale', axis: 0, factor: 0 });
  });

  it('of nothing leaves everything where it is', () => {
    const still: readonly DraggedMotion[] = [
      { kind: 'shift', shift: [0, 0, 0] },
      { kind: 'turn', axis: 0, angle: 0 },
      { kind: 'scale', axis: null, factor: 1 },
    ];
    expect(still.every(isStill)).toBe(true);
    expect(isStill({ kind: 'scale', axis: 1, factor: 0 })).toBe(false);
  });
});
