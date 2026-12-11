// The delete body feature: bodies removed from the part, solids or sheets, e.g. a sheet that only ended an extrusion.
// Bodies are picked by one of their faces.
import type { NameId } from '@purrametric/protocol';
import { type AppState, bodyOfFace, inputView } from '@purrametric/store';

import { command, hasBody, inModel } from '../commands/command';
import { Section, SelectionBox } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  fullPreview,
  nameListField,
  noNumbers,
  ON_BOTH_TABS,
  openPage,
  pickedBody,
  type SpecOf,
} from './feature-module';

type DeleteBodySpec = SpecOf<'deleteBody'>;

/** The field of the bodies to remove, each picked by one of its faces; a pick toggles one. */
const BODIES = nameListField<DeleteBodySpec>(
  { id: 'bodies', label: 'deleteBody.bodies', hint: 'deleteBody.bodiesHint', kinds: ['face'] },
  (spec) => spec.bodies,
  (spec, bodies) => ({ ...spec, bodies }),
  (hit, _, state) => pickedBody(hit, state),
);

/** Whether the feature has a body to remove. */
export function complete(spec: DeleteBodySpec): boolean {
  return spec.bodies.length > 0;
}

/**
 * The parameters of a new delete body feature: the bodies of the selected faces, each once.
 *
 * # Preconditions
 * None.
 */
export function newDeleteBody(state: AppState): DeleteBodySpec {
  const view = inputView(state);
  const bodies = state.selection.map((name) => bodyOfFace(view, name)).filter((body): body is NameId => body !== null);
  return { type: 'deleteBody', bodies: [...new Set(bodies)] };
}

function DeleteBodyPage({ spec, change }: FeaturePageProps<'deleteBody'>) {
  return (
    <Section title="deleteBody.section" icon="deleteBody">
      <SelectionBox field={BODIES} spec={spec} change={change} />
    </Section>
  );
}

/** The delete body feature in the registry. */
export const DELETE_BODY_FEATURE: FeatureModule<'deleteBody'> = {
  kind: 'deleteBody',
  icon: 'deleteBody',
  label: 'token.DeleteBody',
  numbers: noNumbers,
  fields: () => [BODIES],
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: DeleteBodyPage,
  measures: null,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'deleteBody',
      icon: 'deleteBody',
      label: 'token.DeleteBody',
      tip: 'tip.deleteBody',
      enabled: (context) => inModel(context) && hasBody(context.state),
      run: ({ app, ui, state }) => openPage(app, ui, DELETE_BODY_FEATURE, newDeleteBody(state), null),
    }),
  ],
  defaultPreview: fullPreview,
  toolbar: ['deleteBody'],
  group: 'combine',
  tabs: ON_BOTH_TABS,
  treeMenu: [],
  placement: null,
  open: null,
};
