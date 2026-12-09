// The hollow feature (a shell): solids made walls of a thickness, inside or outside their faces. The faces picked are
// opened; every solid one of them lies on is hollowed. A solid picked without such a face is hollowed closed, around a
// cavity. Where the walls meet and where they end at an opening the kernel decides.
import type { FeatureParameter, NameId, Revived } from '@purrametric/protocol';
import { type AppState, inputView } from '@purrametric/store';

import { command, hasBody, inModel } from '../commands/command';
import { ChoiceField, type ChoiceOption, MeasureField, Section, SelectionBox } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  ghostPreview,
  nameListField,
  ON_FEATURES_TAB,
  openPage,
  type PickedObject,
  pickedBody,
  type SpecOf,
} from './feature-module';

type HollowSpec = SpecOf<'hollow'>;

/** On which side of the faces the walls lie. */
type Side = HollowSpec['side'];

/** The thickness of the walls of a new hollow feature in millimetres: a wall that shows on a part of usual size. */
export const DEFAULT_WALL = 2;

/** The side of a new hollow feature: inside, so that the part keeps its size. */
export const DEFAULT_HOLLOW_SIDE: Side = 'inside';

/** The code of the error of a thickness that is not above zero. */
const THICKNESS_FAILURE = 'Parameter.LengthNotPositive';

/**
 * The solid a picked face belongs to, or none for a face of a surface body and for any other object.
 *
 * # Preconditions
 * None.
 */
export function pickedSolid(hit: PickedObject, state: AppState): NameId | null {
  const body = pickedBody(hit, state);
  const solid = inputView(state).bodies.find((candidate) => candidate.name === body)?.solid;
  return solid === true ? body : null;
}

/** The field of the faces to open; a pick toggles one. */
const FACES = nameListField<HollowSpec>(
  { id: 'faces', label: 'hollow.faces', hint: 'hollow.facesHint', kinds: ['face'] },
  (spec) => spec.faces,
  (spec, faces) => ({ ...spec, faces }),
);

/** The field of the solids to hollow closed, each picked by one of its faces; a pick toggles one. */
const BODIES = nameListField<HollowSpec>(
  { id: 'bodies', label: 'hollow.bodies', hint: 'hollow.bodiesHint', kinds: ['face'] },
  (spec) => spec.bodies,
  (spec, bodies) => ({ ...spec, bodies }),
  (hit, _, state) => pickedSolid(hit, state),
);

const SIDES: readonly ChoiceOption<Side>[] = [
  { value: 'inside', label: 'hollow.side.inside' },
  { value: 'outside', label: 'hollow.side.outside' },
];

/** Whether the feature has a face to open or a solid to hollow. */
function complete(spec: HollowSpec): boolean {
  return spec.faces.length > 0 || spec.bodies.length > 0;
}

/**
 * The parameters of a new hollow feature: the selected faces of solids opened, walls of `DEFAULT_WALL` inside.
 *
 * # Preconditions
 * None.
 */
export function newHollow(state: AppState): HollowSpec {
  const view = inputView(state);
  const faces = state.selection.filter((name) => view.faces.has(name) && pickedSolid({ kind: 'face', name }, state));
  return { type: 'hollow', faces, bodies: [], thickness: DEFAULT_WALL, side: DEFAULT_HOLLOW_SIDE };
}

function HollowPage({ spec, failure, change }: FeaturePageProps<'hollow'>) {
  return (
    <Section title="hollow.section" icon="hollow">
      <SelectionBox field={FACES} spec={spec} change={change} />
      <SelectionBox field={BODIES} spec={spec} change={change} />
      <MeasureField
        label="hollow.thickness"
        number={{ type: 'thickness' }}
        unit="length"
        value={spec.thickness}
        change={(thickness) => change({ ...spec, thickness })}
        invalid={failure === THICKNESS_FAILURE}
      />
      <ChoiceField label="hollow.side" value={spec.side} options={SIDES} change={(side) => change({ ...spec, side })} />
    </Section>
  );
}

/** The numbers of a hollowed solid: the thickness of its walls. */
const THICKNESS_NUMBERS: readonly Revived<FeatureParameter>[] = [{ type: 'thickness' }];

/** The hollow feature in the registry. */
export const HOLLOW_FEATURE: FeatureModule<'hollow'> = {
  kind: 'hollow',
  icon: 'hollow',
  label: 'token.Hollow',
  numbers: () => THICKNESS_NUMBERS,
  fields: () => [FACES, BODIES],
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: HollowPage,
  measures: null,
  markers: null,
  commands: [
    command({
      id: 'hollow',
      icon: 'hollow',
      label: 'token.Hollow',
      tip: 'tip.hollow',
      enabled: (context) => inModel(context) && hasBody(context.state),
      run: ({ app, ui, state }) => openPage(app, ui, HOLLOW_FEATURE, newHollow(state), null),
    }),
  ],
  defaultPreview: ghostPreview,
  toolbar: ['hollow'],
  group: 'modify',
  tabs: ON_FEATURES_TAB,
  treeMenu: [],
  placement: null,
  open: null,
};
