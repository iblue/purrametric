// The delete face feature: faces removed from their bodies. A body that loses a face is a sheet of its other faces
// from then on, one sheet per piece where they share no edge any more; the kernel decides that.
import { type AppState, inputView } from '@purrametric/store';

import { command, hasBody, inModel } from '../commands/command';
import { Section, SelectionBox } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  fullPreview,
  nameListField,
  openPage,
  type SpecOf,
  ON_BOTH_TABS,
} from './feature-module';

type DeleteFaceSpec = SpecOf<'deleteFace'>;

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
 * The parameters of a new delete face feature: the selected faces.
 *
 * # Preconditions
 * None.
 */
export function newDeleteFace(state: AppState): DeleteFaceSpec {
  const { faces } = inputView(state);
  return { type: 'deleteFace', faces: state.selection.filter((name) => faces.has(name)) };
}

function DeleteFacePage({ spec, change }: FeaturePageProps<'deleteFace'>) {
  return (
    <Section title="deleteFace.section" icon="deleteFace">
      <SelectionBox field={FACES} spec={spec} change={change} />
    </Section>
  );
}

/** The delete face feature in the registry. */
export const DELETE_FACE_FEATURE: FeatureModule<'deleteFace'> = {
  kind: 'deleteFace',
  icon: 'deleteFace',
  label: 'token.DeleteFace',
  fields: () => [FACES],
  previewable: complete,
  previewModes: true,
  complete,
  Page: DeleteFacePage,
  measures: null,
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
  tabs: ON_BOTH_TABS,
  treeMenu: [],
  placement: null,
  open: null,
};
