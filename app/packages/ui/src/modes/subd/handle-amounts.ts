// The amount a drag of the handle reaches, as one number the user can type instead (the length moved, the angle turned,
// the factor scaled), with the values of the tool Transform that stand for it. A drag gives the direction, the axis or
// the frame and the number; another number with the same direction is the same drag of another size.
import type { SubdValue } from '@purrametric/store';

import type { ExpressionUnit, ValueRange } from '../../features/expression';
import type { MessageKey } from '../../i18n/i18n';
import { AXIS_INDICES, type AxisIndex, type ManipulatorFrame, type Vec } from '../manipulator';
import type { Values } from './tool';

/** The values of the Transform tool that stand for no motion: what a drag starts from and what it returns to. */
export const NEUTRAL_AMOUNT: Readonly<Record<string, SubdValue>> = {
  moveX: 0,
  moveY: 0,
  moveZ: 0,
  turn: 0,
  scaleX: 1,
  scaleY: 1,
  scaleZ: 1,
  extrude: false,
  pivotSet: 0,
};

/** The amount of a drag of the handle. */
export interface HandleAmount {
  /** What the number is, for the field at the handle. */
  readonly label: MessageKey;
  readonly unit: ExpressionUnit;
  /** The numbers that can be typed for it. */
  readonly range: ValueRange;
  /** The number reached, on the wire: millimetres, radians, a factor. */
  readonly value: number;
  /** The values of the tool Transform for the same drag with another number in its place. */
  readonly valuesFor: (value: number) => Values;
}

/** The values `<prefix>X`, `<prefix>Y` and `<prefix>Z` of a vector. */
function vectorValues(prefix: string, vector: Vec): Values {
  return { [`${prefix}X`]: vector[0], [`${prefix}Y`]: vector[1], [`${prefix}Z`]: vector[2] };
}

/**
 * A move by `length` millimetres along a direction. A move along an arrow has a sign, so that any length can be typed
 * for it; one in a plane goes where it was dragged and only its size is a number (`signed` false).
 *
 * # Preconditions
 * `direction` is a unit vector.
 */
export function movedBy(direction: Vec, length: number, signed: boolean): HandleAmount {
  return {
    label: 'handle.moved',
    unit: 'length',
    range: signed ? 'any' : 'nonNegative',
    value: length,
    valuesFor: (mm) => ({
      ...NEUTRAL_AMOUNT,
      ...vectorValues('move', [direction[0] * mm, direction[1] * mm, direction[2] * mm]),
    }),
  };
}

/**
 * A move by a vector (see `movedBy`), of no particular direction where it is the zero vector.
 *
 * # Preconditions
 * None.
 */
export function movedTo(shift: Vec): HandleAmount {
  const length = Math.hypot(shift[0], shift[1], shift[2]);
  const direction: Vec = length === 0 ? [0, 0, 0] : [shift[0] / length, shift[1] / length, shift[2] / length];
  return movedBy(direction, length, false);
}

/**
 * A turn by `angle` radians about an axis.
 *
 * # Preconditions
 * `axis` is a unit vector.
 */
export function turnedBy(axis: Vec, angle: number): HandleAmount {
  return {
    label: 'handle.turned',
    unit: 'angle',
    range: 'any',
    value: angle,
    valuesFor: (turn) => ({ ...NEUTRAL_AMOUNT, about: 'drag', turn, ...vectorValues('axis', axis) }),
  };
}

/**
 * A scaling by `factor` along one of three axes, or along all of them alike with `along` none.
 *
 * # Preconditions
 * The axes are unit vectors that stand on each other, right-handed.
 */
export function scaledBy(axes: ManipulatorFrame['axes'], along: AxisIndex | null, factor: number): HandleAmount {
  const names = ['scaleX', 'scaleY', 'scaleZ'] as const;
  return {
    label: 'handle.scaled',
    unit: 'factor',
    range: 'positive',
    value: factor,
    valuesFor: (by) => ({
      ...NEUTRAL_AMOUNT,
      ...Object.fromEntries(AXIS_INDICES.map((axis) => [names[axis], along === null || along === axis ? by : 1])),
      ...vectorValues('frameX', axes[0]),
      ...vectorValues('frameY', axes[1]),
      ...vectorValues('frameZ', axes[2]),
    }),
  };
}
