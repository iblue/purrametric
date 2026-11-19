// The mirror feature: the mirror images of bodies in a plane (a base plane, a planar face or a construction plane), as
// bodies of their own or united with their originals. Bodies are picked by one of their faces.
import type { NameId } from '@purrametric/protocol';
import { type AppState, bodyOfFace, inputView } from '@purrametric/store';

import { command, hasBody, inModel } from '../commands/command';
import { CheckField, Section, SelectionBox } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  ghostPreview,
  nameListField,
  openPage,
  pickedBody,
  type SpecOf,
  ON_BOTH_TABS,
} from './feature-module';
import { planeChoiceField, startingChoice } from './plane-choice';
import { type ResultKind, tabResultKind } from './tool-body';

type MirrorSpec = SpecOf<'mirror'>;

/** The field of the mirror plane: one base plane, planar face or construction plane. */
const PLANE = planeChoiceField<MirrorSpec>(
  { id: 'plane', label: 'mirror.plane' },
  (spec) => spec.plane,
  (spec, plane) => ({ ...spec, plane }),
);

/** The field of the bodies to mirror, each picked by one of its faces. */
const BODIES = nameListField<MirrorSpec>(
  { id: 'bodies', label: 'mirror.bodies', hint: 'mirror.bodiesHint', kinds: ['face'] },
  (spec) => spec.bodies,
  (spec, bodies) => ({ ...spec, bodies }),
  (hit, _, state) => pickedBody(hit, state),
);

/** Whether the mirror has a body to mirror; its plane it always has. */
export function complete(spec: MirrorSpec): boolean {
  return spec.bodies.length > 0;
}

/**
 * The parameters of a new mirror: in the one selected face or construction plane, else in the default plane; of the
 * bodies of the selected faces, or of the one body of the part if nothing of a body is selected. So a selected planar
 * face mirrors its body in that face. Where new features build solids (`kind`), the bodies are united with their
 * images, as a body mirrored in one of its own faces is meant in most cases; where they build sheets, the images stay
 * bodies of their own: the kernel unites no sheet with its image.
 *
 * # Preconditions
 * None.
 */
export function newMirror(state: AppState, kind: ResultKind): MirrorSpec {
  const view = inputView(state);
  const selected = state.selection
    .map((name) => bodyOfFace(view, name))
    .filter((body): body is NameId => body !== null);
  const [only] = view.bodies;
  const bodies = selected.length === 0 && view.bodies.length === 1 && only !== undefined ? [only.name] : selected;
  return { type: 'mirror', plane: startingChoice(state, null), bodies: [...new Set(bodies)], merge: kind === 'solid' };
}

function MirrorPage({ spec, change }: FeaturePageProps<'mirror'>) {
  return (
    <Section title="mirror.section" icon="mirror">
      <SelectionBox field={PLANE} spec={spec} change={change} />
      <SelectionBox field={BODIES} spec={spec} change={change} />
      <CheckField label="mirror.merge" checked={spec.merge} change={(merge) => change({ ...spec, merge })} />
    </Section>
  );
}

/** The mirror feature in the registry. */
export const MIRROR_FEATURE: FeatureModule<'mirror'> = {
  kind: 'mirror',
  icon: 'mirror',
  label: 'token.Mirror',
  fields: () => [PLANE, BODIES],
  previewable: complete,
  previewModes: true,
  complete,
  Page: MirrorPage,
  measures: null,
  commands: [
    command({
      id: 'mirror',
      icon: 'mirror',
      label: 'token.Mirror',
      tip: 'tip.mirror',
      enabled: (context) => inModel(context) && hasBody(context.state),
      run: ({ app, ui, state, uiState }) =>
        openPage(app, ui, MIRROR_FEATURE, newMirror(state, tabResultKind(uiState)), null),
    }),
  ],
  defaultPreview: ghostPreview,
  toolbar: ['mirror'],
  tabs: ON_BOTH_TABS,
  treeMenu: [],
  placement: null,
  open: null,
};
