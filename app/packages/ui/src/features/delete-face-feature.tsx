// The delete face feature: faces removed from their bodies. By its option a body that loses a face is a sheet of its
// other faces from then on, one sheet per piece where they share no edge any more, or the faces around the hole grow
// until they close it and the body keeps its kind; the kernel decides that.
import { type AppState, inputView } from '@purrametric/store';

import { command, hasBody, inModel } from '../commands/command';
import { ChoiceField, type ChoiceOption, Section, SelectionBox } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  fullPreview,
  nameListField,
  noNumbers,
  ON_BOTH_TABS,
  openPage,
  type SpecOf,
} from './feature-module';

type DeleteFaceSpec = SpecOf<'deleteFace'>;

/** What the feature does with the hole the faces leave. */
type DeleteFaceOption = DeleteFaceSpec['option'];

/** What a new delete face feature does with the hole: it leaves it, as removing faces always did. */
export const DEFAULT_DELETE_FACE_OPTION: DeleteFaceOption = 'delete';

const OPTIONS: readonly ChoiceOption<DeleteFaceOption>[] = [
  { value: 'delete', label: 'deleteFace.option.delete' },
  { value: 'patch', label: 'deleteFace.option.patch' },
];

/** The field of the faces to remove; a pick toggles one. */
const FACES = nameListField<DeleteFaceSpec>(
  { id: 'faces', label: 'deleteFace.faces', hint: 'deleteFace.facesHint', kinds: ['face'] },
  (spec) => spec.faces,
  (spec, faces) => ({ ...spec, faces }),
);

/** Whether the feature has a face to remove. */
export function complete(spec: DeleteFaceSpec): boolean {
  return spec.faces.length > 0;
}

/**
 * The parameters of a new delete face feature: the selected faces, with the hole they leave left open.
 *
 * # Preconditions
 * None.
 */
export function newDeleteFace(state: AppState): DeleteFaceSpec {
  const { faces } = inputView(state);
  return {
    type: 'deleteFace',
    faces: state.selection.filter((name) => faces.has(name)),
    option: DEFAULT_DELETE_FACE_OPTION,
  };
}

function DeleteFacePage({ spec, change }: FeaturePageProps<'deleteFace'>) {
  return (
    <Section title="deleteFace.section" icon="deleteFace">
      <SelectionBox field={FACES} spec={spec} change={change} />
      <ChoiceField
        label="deleteFace.option"
        value={spec.option}
        options={OPTIONS}
        change={(option) => change({ ...spec, option })}
      />
    </Section>
  );
}

/** The delete face feature in the registry. */
export const DELETE_FACE_FEATURE: FeatureModule<'deleteFace'> = {
  kind: 'deleteFace',
  icon: 'deleteFace',
  label: 'token.DeleteFace',
  numbers: noNumbers,
  fields: () => [FACES],
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: DeleteFacePage,
  measures: null,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'deleteFace',
      icon: 'deleteFace',
      label: 'token.DeleteFace',
      tip: 'tip.deleteFace',
      enabled: (context) => inModel(context) && hasBody(context.state),
      run: ({ app, ui, state }) => openPage(app, ui, DELETE_FACE_FEATURE, newDeleteFace(state), null),
    }),
  ],
  defaultPreview: fullPreview,
  toolbar: ['deleteFace'],
  group: 'combine',
  tabs: ON_BOTH_TABS,
  treeMenu: [],
  placement: null,
  open: null,
};
