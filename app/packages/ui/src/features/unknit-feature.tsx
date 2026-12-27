// The unknit feature: faces taken off their bodies as surface bodies of their own, or copies of them; the inverse of a
// knit. The faces picked come off, those side by side together or each alone; a body picked comes apart into its faces.
// What is left of a body, and which faces hang together, the kernel decides.
import { type AppState, bodyOfFace, inputView } from '@purrametric/store';

import { command, hasBody, inModel } from '../commands/command';
import { CheckField, Section, SelectionBox } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  fullPreview,
  nameListField,
  noNumbers,
  ON_SURFACES_TAB,
  openPage,
  pickedBody,
  selectedBodies,
  selectedFaces,
  type SpecOf,
} from './feature-module';

type UnknitSpec = SpecOf<'unknit'>;

/** The field of the faces to take off; a pick toggles one. */
const FACES = nameListField<UnknitSpec>(
  { id: 'faces', label: 'unknit.faces', hint: 'unknit.facesHint', kinds: ['face'] },
  (spec) => spec.faces,
  (spec, faces) => ({ ...spec, faces }),
);

/** The field of the bodies to take apart, each picked by one of its faces; a pick toggles one. */
const BODIES = nameListField<UnknitSpec>(
  { id: 'bodies', label: 'unknit.bodies', hint: 'unknit.bodiesHint', kinds: ['face'] },
  (spec) => spec.bodies,
  (spec, bodies) => ({ ...spec, bodies }),
  (hit, _, state) => pickedBody(hit, state),
);

/** Whether the feature has a face to take off or a body to take apart. */
function complete(spec: UnknitSpec): boolean {
  return spec.faces.length > 0 || spec.bodies.length > 0;
}

/**
 * The parameters of a new unknit feature: the selected faces taken off their bodies, those side by side together, and
 * the bodies selected without a face of them taken apart.
 *
 * # Preconditions
 * None.
 */
export function newUnknit(state: AppState): UnknitSpec {
  const faces = selectedFaces(state);
  const view = inputView(state);
  const touched = new Set(faces.map((face) => bodyOfFace(view, face)));
  const bodies = selectedBodies(state).filter((body) => !touched.has(body));
  return { type: 'unknit', faces, bodies, together: true, keep: false };
}

function UnknitPage({ spec, change }: FeaturePageProps<'unknit'>) {
  return (
    <Section title="unknit.section" icon="unknit">
      <SelectionBox field={FACES} spec={spec} change={change} />
      <CheckField
        label="unknit.together"
        checked={spec.together}
        change={(together) => change({ ...spec, together })}
      />
      <SelectionBox field={BODIES} spec={spec} change={change} />
      <CheckField label="unknit.keep" checked={spec.keep} change={(keep) => change({ ...spec, keep })} />
    </Section>
  );
}

/** The unknit feature in the registry. */
export const UNKNIT_FEATURE: FeatureModule<'unknit'> = {
  kind: 'unknit',
  icon: 'unknit',
  label: 'token.Unknit',
  numbers: noNumbers,
  fields: () => [FACES, BODIES],
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: UnknitPage,
  measures: null,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'unknit',
      icon: 'unknit',
      label: 'token.Unknit',
      tip: 'tip.unknit',
      enabled: (context) => inModel(context) && hasBody(context.state),
      run: ({ app, ui, state }) => openPage(app, ui, UNKNIT_FEATURE, newUnknit(state), null),
    }),
  ],
  defaultPreview: fullPreview,
  toolbar: ['unknit'],
  group: 'modify',
  tabs: ON_SURFACES_TAB,
  treeMenu: [],
  placement: null,
  open: null,
};
