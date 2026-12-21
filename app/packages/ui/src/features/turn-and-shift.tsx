// The shift and the one turn of a motion about a frame the kernel reports, as Move Face and Transform Sketch have them:
// the fields of their numbers on a page, and the arrows, squares and arcs of the manipulator that change the same
// numbers. The motion turns about one axis of its frame at a time.
import type { Coordinate, FeatureParameter, Revived } from '@purrametric/protocol';

import type { AxisIndex, Handle } from '../modes/manipulator';
import { ChoiceField, type ChoiceOption, MeasureField } from './fields';
import type { FeatureManipulator } from './feature-module';
import { snapped } from './stepping';

/** A shift along the axes of a frame, in mm, and a turn by `angle` radians about its axis `axis`. */
export interface TurnAndShift {
  readonly shift: readonly [number, number, number];
  readonly axis: Coordinate;
  readonly angle: number;
}

/** The axes of a frame, in the order of the components of a vector. */
const AXES: readonly [Coordinate, Coordinate, Coordinate] = ['x', 'y', 'z'];

/** The components of the shift, in the order of the axes. */
const COMPONENTS = [
  { index: 0, label: 'motion.dx', axis: 'x' },
  { index: 1, label: 'motion.dy', axis: 'y' },
  { index: 2, label: 'motion.dz', axis: 'z' },
] as const;

/** The options of the axis of the turn. */
const TURN_AXES: readonly ChoiceOption<Coordinate>[] = [
  { value: 'x', label: 'axis.x' },
  { value: 'y', label: 'axis.y' },
  { value: 'z', label: 'axis.z' },
];

/** The angle of the turn, as a number of the feature. */
export const TURN_ANGLE: Revived<FeatureParameter> = { type: 'angle' };

/** The component of the shift along an axis of the frame, as a number of the feature. */
export function shiftNumber(axis: AxisIndex): Revived<FeatureParameter> {
  return { type: 'vector', axis: AXES[axis] };
}

/** The numbers of a shift and a turn: the components of the shift along x, y and z, then the angle. */
export const TURN_AND_SHIFT_NUMBERS: readonly Revived<FeatureParameter>[] = [
  shiftNumber(0),
  shiftNumber(1),
  shiftNumber(2),
  TURN_ANGLE,
];

/** Properties of the fields of a shift and a turn. */
export interface TurnAndShiftFieldsProps {
  readonly motion: TurnAndShift;
  readonly change: (motion: TurnAndShift) => void;
  /** Whether a number of the motion is why the feature failed: the fields are marked, as an invalid entry is. */
  readonly invalid: boolean;
}

/** The fields of a shift and a turn: the three components of the shift, the axis of the turn and its angle. */
export function TurnAndShiftFields({ motion, change, invalid }: TurnAndShiftFieldsProps) {
  return (
    <>
      {COMPONENTS.map(({ index, label, axis }) => (
        <MeasureField
          key={label}
          label={label}
          number={{ type: 'vector', axis }}
          unit="length"
          range="any"
          value={motion.shift[index]}
          change={(value) => {
            const shift: [number, number, number] = [...motion.shift];
            shift[index] = value;
            change({ ...motion, shift });
          }}
          invalid={invalid}
        />
      ))}
      <ChoiceField
        label="motion.axis"
        value={motion.axis}
        options={TURN_AXES}
        change={(axis) => change({ ...motion, axis })}
      />
      <MeasureField
        label="motion.angle"
        number={TURN_ANGLE}
        unit="angle"
        range="any"
        value={motion.angle}
        change={(angle) => change({ ...motion, angle })}
        invalid={invalid}
      />
    </>
  );
}

/** A component of the shift after a drag by `travel` along its axis: on the nearest step, or as it was without one. */
function shiftedBy(value: number, travel: number): number {
  return travel === 0 ? value : snapped('length', value + travel, 'any');
}

/**
 * The handles of a shift and a turn of parameters of type `S` that hold them where `get` and `set` say, in the axes
 * of the manipulator's frame: an arrow or a square adds to the components of the shift along its axes, an arc adds to
 * the angle. The motion has one turn: while its angle is not 0, only the arc about its axis shows; an arc dragged from
 * the angle 0 makes its axis that of the turn. They have no box that scales. A number a drag changes goes to the
 * nearest step, the others stay as they are.
 *
 * # Preconditions
 * `set` stores the motion so that `get` returns it.
 */
export function turnAndShiftHandles<S>(
  get: (spec: S) => TurnAndShift,
  set: (spec: S, motion: TurnAndShift) => S,
): Omit<FeatureManipulator<S>, 'scaled'> {
  return {
    numbers(spec, handle: Handle) {
      switch (handle.kind) {
        case 'move':
          return [shiftNumber(handle.axis)];
        case 'plane':
          return handle.axes.map(shiftNumber);
        case 'turn': {
          const motion = get(spec);
          return motion.angle === 0 || motion.axis === AXES[handle.axis] ? [TURN_ANGLE] : null;
        }
        case 'scaleAll':
        case 'scale':
          return null;
      }
    },
    shifted(spec, by) {
      const motion = get(spec);
      const [x, y, z] = motion.shift;
      return set(spec, { ...motion, shift: [shiftedBy(x, by[0]), shiftedBy(y, by[1]), shiftedBy(z, by[2])] });
    },
    turned(spec, axis, angle) {
      const motion = get(spec);
      const from = motion.axis === AXES[axis] ? motion.angle : 0;
      return set(spec, { ...motion, axis: AXES[axis], angle: snapped('angle', from + angle, 'any') });
    },
  };
}
