// The knit feature: surface bodies joined along the boundary edges they share into one surface body, or into a solid
// where the result is closed; with the gap control, also where the boundaries lie apart within a tolerance of its own.
// The bodies are picked by one of their faces. Which edges lie on each other, which bodies are turned and whether the
// result is closed the kernel decides.
import type { FeatureParameter, NameId, Revived } from '@purrametric/protocol';
import { type AppState, bodyOfFace, inputView } from '@purrametric/store';

import { command, hasBody, inModel } from '../commands/command';
import { CheckField, ChoiceField, type ChoiceOption, MeasureField, Section, SelectionBox } from './fields';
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

type KnitSpec = SpecOf<'knit'>;

/** What the surface bodies become. */
type Result = KnitSpec['result'];

/**
 * What a new knit feature makes of its bodies: one surface body, which every set of surfaces that share boundary
 * edges gives. A solid is the choice for surfaces that close, and fails where they do not.
 */
export const DEFAULT_KNIT_RESULT: Result = 'sheet';

/**
 * The tolerance the gap control starts with, in millimetres: half the largest tolerance an edge of the kernel holds
 * (10⁻³ mm), which the gaps of curves drawn onto edges and of imported surfaces lie below.
 */
export const DEFAULT_KNIT_TOLERANCE = 0.0005;

/** The codes of the errors of a tolerance not above zero and of one above the bound. */
const TOLERANCE_FAILURES: ReadonlySet<string> = new Set([
  'Parameter.LengthNotPositive',
  'Parameter.ToleranceAboveBound',
]);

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
  return { type: 'knit', bodies: [...new Set(bodies)], result: DEFAULT_KNIT_RESULT, tolerance: null };
}

function KnitPage({ spec, failure, change }: FeaturePageProps<'knit'>) {
  const tolerance = spec.tolerance;
  return (
    <Section title="knit.section" icon="knit">
      <SelectionBox field={BODIES} spec={spec} change={change} />
      <ChoiceField
        label="knit.result"
        value={spec.result}
        options={RESULTS}
        change={(result) => change({ ...spec, result })}
      />
      <CheckField
        label="knit.gapControl"
        checked={tolerance !== null}
        change={(on) => change({ ...spec, tolerance: on ? DEFAULT_KNIT_TOLERANCE : null })}
      />
      {tolerance !== null && (
        <MeasureField
          label="knit.tolerance"
          number={TOLERANCE}
          unit="length"
          value={tolerance}
          change={(value) => change({ ...spec, tolerance: value })}
          invalid={failure !== null && TOLERANCE_FAILURES.has(failure)}
        />
      )}
    </Section>
  );
}

/** The number of the tolerance of the gap control. */
const TOLERANCE: Revived<FeatureParameter> = { type: 'tolerance' };

/** The numbers of a knit with the gap control: its tolerance. */
const TOLERANCE_NUMBERS: readonly Revived<FeatureParameter>[] = [TOLERANCE];

/** No numbers: a knit without the gap control has none to type. */
const NO_NUMBERS: readonly Revived<FeatureParameter>[] = [];

/** The knit feature in the registry. */
export const KNIT_FEATURE: FeatureModule<'knit'> = {
  kind: 'knit',
  icon: 'knit',
  label: 'token.Knit',
  numbers: (spec) => (spec.tolerance === null ? NO_NUMBERS : TOLERANCE_NUMBERS),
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
