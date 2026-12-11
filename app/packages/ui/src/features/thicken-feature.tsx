// The thicken feature: surface bodies made solids of a thickness, in front of their faces, behind them or on both
// sides. The bodies are picked by one of their faces. Where the offsets of the faces meet and how the sides close
// the kernel decides.
import type { FeatureParameter, NameId, Revived } from '@purrametric/protocol';
import { type AppState, bodyOfFace, inputView } from '@purrametric/store';

import { command, hasBody, inModel } from '../commands/command';
import { ChoiceField, type ChoiceOption, MeasureField, Section, SelectionBox } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  ghostPreview,
  nameListField,
  ON_SURFACES_TAB,
  openPage,
  type SpecOf,
} from './feature-module';
import { pickedSheet } from './trim-surface-feature';

type ThickenSpec = SpecOf<'thicken'>;

/** On which side of the surface bodies the thickness lies. */
type Side = ThickenSpec['side'];

/** The thickness of a new thicken feature in millimetres: a wall that shows on a part of usual size. */
export const DEFAULT_THICKNESS = 2;

/** The side of a new thicken feature: in front of the faces, where the user looks at them. */
export const DEFAULT_THICKEN_SIDE: Side = 'front';

/** The code of the error of a thickness that is not above zero. */
const THICKNESS_FAILURE = 'Parameter.LengthNotPositive';

/** The field of the surface bodies to thicken, each picked by one of its faces; a pick toggles one. */
const BODIES = nameListField<ThickenSpec>(
  { id: 'bodies', label: 'thicken.bodies', hint: 'thicken.bodiesHint', kinds: ['face'] },
  (spec) => spec.bodies,
  (spec, bodies) => ({ ...spec, bodies }),
  (hit, _, state) => pickedSheet(hit, state),
);

const SIDES: readonly ChoiceOption<Side>[] = [
  { value: 'front', label: 'thicken.side.front' },
  { value: 'behind', label: 'thicken.side.behind' },
  { value: 'both', label: 'thicken.side.both' },
];

/** Whether the feature has a surface body to thicken. */
function complete(spec: ThickenSpec): boolean {
  return spec.bodies.length > 0;
}

/**
 * The parameters of a new thicken feature: the surface bodies of the selected faces, each once, thickened by
 * `DEFAULT_THICKNESS` in front of their faces.
 *
 * # Preconditions
 * None.
 */
export function newThicken(state: AppState): ThickenSpec {
  const view = inputView(state);
  const sheets = new Set(view.bodies.filter((body) => !body.solid).map((body) => body.name));
  const bodies = state.selection
    .map((name) => bodyOfFace(view, name))
    .filter((body): body is NameId => body !== null && sheets.has(body));
  return { type: 'thicken', bodies: [...new Set(bodies)], thickness: DEFAULT_THICKNESS, side: DEFAULT_THICKEN_SIDE };
}

function ThickenPage({ spec, failure, change }: FeaturePageProps<'thicken'>) {
  return (
    <Section title="thicken.section" icon="thicken">
      <SelectionBox field={BODIES} spec={spec} change={change} />
      <MeasureField
        label="thicken.thickness"
        number={{ type: 'thickness' }}
        unit="length"
        value={spec.thickness}
        change={(thickness) => change({ ...spec, thickness })}
        invalid={failure === THICKNESS_FAILURE}
      />
      <ChoiceField
        label="thicken.side"
        value={spec.side}
        options={SIDES}
        change={(side) => change({ ...spec, side })}
      />
    </Section>
  );
}

/** The numbers of a thickened sheet: its thickness. */
const THICKNESS_NUMBERS: readonly Revived<FeatureParameter>[] = [{ type: 'thickness' }];

/** The thicken feature in the registry. */
export const THICKEN_FEATURE: FeatureModule<'thicken'> = {
  kind: 'thicken',
  icon: 'thicken',
  label: 'token.Thicken',
  numbers: () => THICKNESS_NUMBERS,
  fields: () => [BODIES],
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: ThickenPage,
  measures: null,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'thicken',
      icon: 'thicken',
      label: 'token.Thicken',
      tip: 'tip.thicken',
      enabled: (context) => inModel(context) && hasBody(context.state),
      run: ({ app, ui, state }) => openPage(app, ui, THICKEN_FEATURE, newThicken(state), null),
    }),
  ],
  defaultPreview: ghostPreview,
  toolbar: ['thicken'],
  group: 'modify',
  tabs: ON_SURFACES_TAB,
  treeMenu: [],
  placement: null,
  open: null,
};
