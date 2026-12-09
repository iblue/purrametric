// The move face feature: faces of solids moved along their normals by a distance, out of the material or into it. The
// faces around them follow, and every face keeps its name. Where the faces meet again and whether they still do, the
// kernel decides. The distance shows in the 3D view as a mark to drag, on the normal of the first face chosen.
import type { FeatureParameter, Revived } from '@purrametric/protocol';
import { type AppState, inputView } from '@purrametric/store';

import { command, hasBody, inModel } from '../commands/command';
import { DirectionToggle, MeasureField, Section, SelectionBox } from './fields';
import {
  type FeatureMeasures,
  type FeatureModule,
  type FeaturePageProps,
  ghostPreview,
  nameListField,
  ON_FEATURES_TAB,
  openPage,
  pickedSolid,
  type SpecOf,
} from './feature-module';

type MoveFaceSpec = SpecOf<'moveFace'>;

/** The distance of a new move face feature in millimetres: a step that shows on a part of usual size. */
export const DEFAULT_MOVE_DISTANCE = 1;

/** The code of the error of a distance that is not above zero. */
const DISTANCE_FAILURE = 'Parameter.LengthNotPositive';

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
 * The parameters of a new move face feature: the selected faces of solids, moved by `DEFAULT_MOVE_DISTANCE` out of the
 * material.
 *
 * # Preconditions
 * None.
 */
export function newMoveFace(state: AppState): MoveFaceSpec {
  const view = inputView(state);
  const faces = state.selection.filter((name) => view.faces.has(name) && pickedSolid({ kind: 'face', name }, state));
  return { type: 'moveFace', faces, distance: DEFAULT_MOVE_DISTANCE, flip: false };
}

function MoveFacePage({ spec, failure, change }: FeaturePageProps<'moveFace'>) {
  return (
    <Section title="moveFace.section" icon="moveFace">
      <SelectionBox field={FACES} spec={spec} change={change} />
      <MeasureField
        label="moveFace.distance"
        number={{ type: 'distance' }}
        unit="length"
        value={spec.distance}
        change={(distance) => change({ ...spec, distance })}
        invalid={failure === DISTANCE_FAILURE}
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
  );
}

/** The numbers of a move of faces: its distance. */
const DISTANCE_NUMBERS: readonly Revived<FeatureParameter>[] = [{ type: 'distance' }];

/**
 * The distance of a move of faces, the one number the 3D view shows as a mark: a length above zero, along the normal of
 * the first face chosen and against it once the direction is reversed, as the kernel places it.
 */
export const MOVE_FACE_MEASURES: FeatureMeasures<MoveFaceSpec> = {
  unit: () => 'length',
  range: () => 'positive',
  value: (spec, parameter) => (parameter.type === 'distance' ? spec.distance : null),
  withValue: (spec, parameter, distance) => (parameter.type === 'distance' ? { ...spec, distance } : spec),
};

/** The move face feature in the registry. */
export const MOVE_FACE_FEATURE: FeatureModule<'moveFace'> = {
  kind: 'moveFace',
  icon: 'moveFace',
  label: 'token.MoveFace',
  numbers: () => DISTANCE_NUMBERS,
  fields: () => [FACES],
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: MoveFacePage,
  measures: MOVE_FACE_MEASURES,
  markers: null,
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
