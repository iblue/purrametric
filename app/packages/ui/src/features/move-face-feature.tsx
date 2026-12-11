// The move face feature, the command Edit Face: faces of solids moved by a motion (a shift, a turn about one axis and a
// scaling, about the middle of the faces) and then along their normals by a distance, out of the material or into it.
// The faces around them follow, and every face keeps its name. What a motion does to a face (nothing, where it moves the
// face within itself), where the faces meet again and whether they still do, the kernel decides. The motion shows in
// the 3D view as a manipulator to drag, at the frame the kernel reports; the distance as a mark to drag, on the normal
// of the first face chosen.
import type { Coordinate, FeatureParameter, Revived } from '@purrametric/protocol';
import type { AppState } from '@purrametric/store';

import { command, hasBody, inModel } from '../commands/command';
import type { AxisIndex, Handle } from '../modes/manipulator';
import { ChoiceField, type ChoiceOption, DirectionToggle, MeasureField, Section, SelectionBox } from './fields';
import {
  type FeatureManipulator,
  type FeatureMeasures,
  type FeatureModule,
  type FeaturePageProps,
  ghostPreview,
  nameListField,
  ON_FEATURES_TAB,
  openPage,
  pickedSolid,
  selectedSolidFaces,
  type SpecOf,
} from './feature-module';
import { snapped } from './stepping';

type MoveFaceSpec = SpecOf<'moveFace'>;
type FaceMotion = MoveFaceSpec['motion'];
type MotionSpace = FaceMotion['space'];

/**
 * The distance of a new move face feature in millimetres: none, so that a new feature changes nothing until a handle
 * is dragged or a number typed.
 */
export const DEFAULT_MOVE_DISTANCE = 0;

/**
 * The motion of a new move face feature: one that moves nothing, in the frame of the first face, whose z is the normal
 * of the face.
 */
export const NEUTRAL_MOTION: FaceMotion = { space: 'face', shift: [0, 0, 0], axis: 'z', angle: 0, factor: 1 };

/** The codes of the errors of the numbers of the motion and of the distance. */
const NUMBER_FAILURES: ReadonlySet<string> = new Set([
  'Parameter.MotionUndetermined',
  'Parameter.DistanceNegative',
  'Parameter.ScaleNotPositive',
]);

/** The axes of a frame, in the order of the components of a vector. */
const AXES: readonly [Coordinate, Coordinate, Coordinate] = ['x', 'y', 'z'];

/** The components of the shift, in the order of the axes. */
const COMPONENTS = [
  { index: 0, label: 'moveFace.dx', axis: 'x' },
  { index: 1, label: 'moveFace.dy', axis: 'y' },
  { index: 2, label: 'moveFace.dz', axis: 'z' },
] as const;

/** The options of the frame of the motion. */
const SPACES: readonly ChoiceOption<MotionSpace>[] = [
  { value: 'face', label: 'moveFace.space.face' },
  { value: 'world', label: 'moveFace.space.world' },
];

/** The options of the axis of the turn. */
const TURN_AXES: readonly ChoiceOption<Coordinate>[] = [
  { value: 'x', label: 'axis.x' },
  { value: 'y', label: 'axis.y' },
  { value: 'z', label: 'axis.z' },
];

/** The field of the faces to move, of solids only; a pick toggles one. */
const FACES = nameListField<MoveFaceSpec>(
  { id: 'faces', label: 'moveFace.faces', hint: 'moveFace.facesHint', kinds: ['face'] },
  (spec) => spec.faces,
  (spec, faces) => ({ ...spec, faces }),
  (hit, _, state) => (hit.kind === 'face' && pickedSolid(hit, state) !== null ? hit.name : null),
);

/** Whether the feature has a face to move. */
function complete(spec: MoveFaceSpec): boolean {
  return spec.faces.length > 0;
}

/**
 * The parameters of a new move face feature: the selected faces of solids, with the motion that moves nothing and the
 * distance `DEFAULT_MOVE_DISTANCE`.
 *
 * # Preconditions
 * None.
 */
export function newMoveFace(state: AppState): MoveFaceSpec {
  const faces = selectedSolidFaces(state);
  return { type: 'moveFace', faces, distance: DEFAULT_MOVE_DISTANCE, flip: false, motion: NEUTRAL_MOTION };
}

function MoveFacePage({ spec, failure, change }: FeaturePageProps<'moveFace'>) {
  const { motion } = spec;
  const invalid = failure !== null && NUMBER_FAILURES.has(failure);
  const set = (next: FaceMotion) => change({ ...spec, motion: next });
  return (
    <>
      <Section title="moveFace.section" icon="moveFace">
        <SelectionBox field={FACES} spec={spec} change={change} />
      </Section>
      <Section title="moveFace.motionSection" icon="moveFace">
        <ChoiceField
          label="moveFace.space"
          value={motion.space}
          options={SPACES}
          change={(space) => set({ ...motion, space })}
        />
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
              set({ ...motion, shift });
            }}
            invalid={invalid}
          />
        ))}
        <ChoiceField
          label="moveFace.axis"
          value={motion.axis}
          options={TURN_AXES}
          change={(axis) => set({ ...motion, axis })}
        />
        <MeasureField
          label="moveFace.angle"
          number={{ type: 'angle' }}
          unit="angle"
          range="any"
          value={motion.angle}
          change={(angle) => set({ ...motion, angle })}
          invalid={invalid}
        />
        <MeasureField
          label="moveFace.factor"
          number={{ type: 'factor' }}
          unit="factor"
          range="positive"
          value={motion.factor}
          change={(factor) => set({ ...motion, factor })}
          invalid={invalid}
        />
      </Section>
      <Section title="moveFace.offsetSection" icon="moveFace">
        <MeasureField
          label="moveFace.distance"
          number={{ type: 'distance' }}
          unit="length"
          range="nonNegative"
          value={spec.distance}
          change={(distance) => change({ ...spec, distance })}
          invalid={invalid}
          leading={
            <DirectionToggle
              label="moveFace.reverse"
              hint="moveFace.reverseHint"
              pressed={spec.flip}
              change={(flip) => change({ ...spec, flip })}
            />
          }
        />
      </Section>
    </>
  );
}

/** The component of the shift along an axis of the frame, as a number of the feature. */
function shiftNumber(axis: AxisIndex): Revived<FeatureParameter> {
  return { type: 'vector', axis: AXES[axis] };
}

const DISTANCE: Revived<FeatureParameter> = { type: 'distance' };
const ANGLE: Revived<FeatureParameter> = { type: 'angle' };
const FACTOR: Revived<FeatureParameter> = { type: 'factor' };

/** The numbers of a move of faces: its distance, the components of its shift, its angle and its factor. */
const NUMBERS: readonly Revived<FeatureParameter>[] = [
  DISTANCE,
  shiftNumber(0),
  shiftNumber(1),
  shiftNumber(2),
  ANGLE,
  FACTOR,
];

/**
 * The distance of a move of faces, the one number the 3D view shows as a mark: a length that is not negative, along
 * the normal of the first face chosen and against it once the direction is reversed, as the kernel places it.
 */
export const MOVE_FACE_MEASURES: FeatureMeasures<MoveFaceSpec> = {
  unit: () => 'length',
  range: () => 'nonNegative',
  value: (spec, parameter) => (parameter.type === 'distance' ? spec.distance : null),
  withValue: (spec, parameter, distance) => (parameter.type === 'distance' ? { ...spec, distance } : spec),
};

/** A component of the shift after a drag by `travel` along its axis: on the nearest step, or as it was without one. */
function shiftedBy(value: number, travel: number): number {
  return travel === 0 ? value : snapped('length', value + travel, 'any');
}

/**
 * The manipulator of a move of faces, at the middle of the faces moved by the shift, with the axes of the frame of the
 * motion: an arrow or a square adds to the components of the shift along its axes, the box at the centre multiplies the
 * factor, an arc adds to the angle. The motion has one turn: while its angle is not 0, only the arc about its axis
 * shows; an arc dragged from the angle 0 makes its axis that of the turn. No box scales along one axis alone. A number a
 * drag changes goes to the nearest step, the others stay as they are.
 */
export const MOVE_FACE_MANIPULATOR: FeatureManipulator<MoveFaceSpec> = {
  numbers(spec, handle: Handle) {
    switch (handle.kind) {
      case 'move':
        return [shiftNumber(handle.axis)];
      case 'plane':
        return handle.axes.map(shiftNumber);
      case 'turn':
        return spec.motion.angle === 0 || spec.motion.axis === AXES[handle.axis] ? [ANGLE] : null;
      case 'scaleAll':
        return [FACTOR];
      case 'scale':
        return null;
    }
  },
  shifted(spec, by) {
    const [x, y, z] = spec.motion.shift;
    const shift: [number, number, number] = [shiftedBy(x, by[0]), shiftedBy(y, by[1]), shiftedBy(z, by[2])];
    return { ...spec, motion: { ...spec.motion, shift } };
  },
  turned(spec, axis, angle) {
    const from = spec.motion.axis === AXES[axis] ? spec.motion.angle : 0;
    return { ...spec, motion: { ...spec.motion, axis: AXES[axis], angle: snapped('angle', from + angle, 'any') } };
  },
  scaled(spec, factor) {
    return { ...spec, motion: { ...spec.motion, factor: snapped('factor', spec.motion.factor * factor, 'positive') } };
  },
};

/** The move face feature in the registry. */
export const MOVE_FACE_FEATURE: FeatureModule<'moveFace'> = {
  kind: 'moveFace',
  icon: 'moveFace',
  label: 'token.MoveFace',
  numbers: () => NUMBERS,
  fields: () => [FACES],
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: MoveFacePage,
  measures: MOVE_FACE_MEASURES,
  markers: null,
  manipulator: MOVE_FACE_MANIPULATOR,
  commands: [
    command({
      id: 'moveFace',
      icon: 'moveFace',
      label: 'token.MoveFace',
      tip: 'tip.moveFace',
      enabled: (context) => inModel(context) && hasBody(context.state),
      run: ({ app, ui, state }) => openPage(app, ui, MOVE_FACE_FEATURE, newMoveFace(state), null),
    }),
  ],
  defaultPreview: ghostPreview,
  toolbar: ['moveFace'],
  group: 'modify',
  tabs: ON_FEATURES_TAB,
  treeMenu: [],
  placement: null,
  open: null,
};
