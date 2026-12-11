// The knit feature: surface bodies joined along the boundary edges they share into one surface body, or into a solid
// where the result is closed. The bodies are picked by one of their faces. Which edges lie on each other, which
// bodies are turned and whether the result is closed the kernel decides.
import type { NameId } from '@purrametric/protocol';
import { type AppState, bodyOfFace, inputView } from '@purrametric/store';

import { command, hasBody, inModel } from '../commands/command';
import { ChoiceField, type ChoiceOption, Section, SelectionBox } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  ghostPreview,
  nameListField,
  noNumbers,
  ON_SURFACES_TAB,
  openPage,
  type SpecOf,
} from './feature-module';
import { pickedSheet } from './trim-surface-feature';

type KnitSpec = SpecOf<'knit'>;

/** What the surface bodies become. */
type Result = KnitSpec['result'];

/**
 * What a new knit feature makes of its bodies: one surface body, which every set of surfaces that share boundary
 * edges gives. A solid is the choice for surfaces that close, and fails where they do not.
 */
export const DEFAULT_KNIT_RESULT: Result = 'sheet';

/**
 * The field of the surface bodies to knit, each picked by one of its faces, in the order picked; a pick toggles one.
 * The first gives the result its body and its name.
 */
const BODIES = nameListField<KnitSpec>(
  { id: 'bodies', label: 'knit.bodies', hint: 'knit.bodiesHint', kinds: ['face'] },
  (spec) => spec.bodies,
  (spec, bodies) => ({ ...spec, bodies }),
  (hit, _, state) => pickedSheet(hit, state),
);

const RESULTS: readonly ChoiceOption<Result>[] = [
  { value: 'sheet', label: 'knit.result.sheet' },
  { value: 'solid', label: 'knit.result.solid' },
];

/** Whether the feature has a surface body to knit. */
function complete(spec: KnitSpec): boolean {
  return spec.bodies.length > 0;
}

/**
 * The parameters of a new knit feature: the surface bodies of the selected faces, each once, in the order selected,
 * knit into a solid.
 *
 * # Preconditions
 * None.
 */
export function newKnit(state: AppState): KnitSpec {
  const view = inputView(state);
  const sheets = new Set(view.bodies.filter((body) => !body.solid).map((body) => body.name));
  const bodies = state.selection
    .map((name) => bodyOfFace(view, name))
    .filter((body): body is NameId => body !== null && sheets.has(body));
  return { type: 'knit', bodies: [...new Set(bodies)], result: DEFAULT_KNIT_RESULT };
}

function KnitPage({ spec, change }: FeaturePageProps<'knit'>) {
  return (
    <Section title="knit.section" icon="knit">
      <SelectionBox field={BODIES} spec={spec} change={change} />
      <ChoiceField
        label="knit.result"
        value={spec.result}
        options={RESULTS}
        change={(result) => change({ ...spec, result })}
      />
    </Section>
  );
}

/** The knit feature in the registry. */
export const KNIT_FEATURE: FeatureModule<'knit'> = {
  kind: 'knit',
  icon: 'knit',
  label: 'token.Knit',
  numbers: noNumbers,
  fields: () => [BODIES],
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: KnitPage,
  measures: null,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'knit',
      icon: 'knit',
      label: 'token.Knit',
      tip: 'tip.knit',
      enabled: (context) => inModel(context) && hasBody(context.state),
      run: ({ app, ui, state }) => openPage(app, ui, KNIT_FEATURE, newKnit(state), null),
    }),
  ],
  defaultPreview: ghostPreview,
  toolbar: ['knit'],
  group: 'modify',
  tabs: ON_SURFACES_TAB,
  treeMenu: [],
  placement: null,
  open: null,
};
