// The move face feature, the command Edit Face: faces of solids moved by a motion (a shift, a turn about one axis and a
// scaling, about the middle of the faces) and then along their normals by a distance, out of the material or into it.
// The faces around them follow, and every face keeps its name. What a motion does to a face (nothing, where it moves the
// face within itself), where the faces meet again and whether they still do, the kernel decides. The motion shows in
// the 3D view as a manipulator to drag, at the frame the kernel reports; the distance as a mark to drag, on the normal
// of the first face chosen.
import type { FeatureParameter, Revived } from '@purrametric/protocol';
import type { AppState } from '@purrametric/store';

import { command, hasBody, inModel } from '../commands/command';
import type { Handle } from '../modes/manipulator';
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
import { TURN_AND_SHIFT_NUMBERS, TurnAndShiftFields, turnAndShiftHandles } from './turn-and-shift';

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

/** The options of the frame of the motion. */
const SPACES: readonly ChoiceOption<MotionSpace>[] = [
  { value: 'face', label: 'moveFace.space.face' },
  { value: 'world', label: 'moveFace.space.world' },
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
        <TurnAndShiftFields
          motion={motion}
          change={(next) => set({ ...motion, ...next, shift: [...next.shift] })}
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

const DISTANCE: Revived<FeatureParameter> = { type: 'distance' };
const FACTOR: Revived<FeatureParameter> = { type: 'factor' };

/** The numbers of a move of faces: its distance, the components of its shift, its angle and its factor. */
const NUMBERS: readonly Revived<FeatureParameter>[] = [DISTANCE, ...TURN_AND_SHIFT_NUMBERS, FACTOR];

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

/** The handles of the shift and the turn of a move of faces (see `turnAndShiftHandles`). */
const TURN_AND_SHIFT = turnAndShiftHandles<MoveFaceSpec>(
  (spec) => spec.motion,
  (spec, motion) => ({ ...spec, motion: { ...spec.motion, ...motion, shift: [...motion.shift] } }),
);

/**
 * The manipulator of a move of faces, at the middle of the faces moved by the shift, with the axes of the frame of the
 * motion: the arrows, squares and arcs of its shift and turn (see `turnAndShiftHandles`), and the box at the centre,
 * which multiplies the factor. No box scales along one axis alone. A number a drag changes goes to the nearest step,
 * the others stay as they are.
 */
export const MOVE_FACE_MANIPULATOR: FeatureManipulator<MoveFaceSpec> = {
  ...TURN_AND_SHIFT,
  numbers: (spec, handle: Handle) => (handle.kind === 'scaleAll' ? [FACTOR] : TURN_AND_SHIFT.numbers(spec, handle)),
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
