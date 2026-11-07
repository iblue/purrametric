// The loft feature: regions of several sketches, one section per sketch in the order they are picked, lofted into a
// body through the sections; optionally the corner point of a section where the matching of the sections begins; and
// what happens to the body (a new body, added to, removed from or intersected with bodies of a scope).
import { command, inModel } from '../commands/command';
import { Section, SelectionBox } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  openPage,
  optionalNameField,
  type SelectionField,
  type SpecOf,
} from './feature-module';
import {
  newOperation,
  operationComplete,
  OperationSection,
  RegionsSection,
  regionsField,
  scopeField,
  selectedRegions,
} from './tool-body';
import type { AppState } from '@purrametric/store';

type LoftSpec = SpecOf<'loft'>;

/**
 * The fewest regions a loft can be built from: one for each of a first and a last section. Whether they lie in two
 * sketches the kernel decides, and says so if they do not.
 */
export const MIN_LOFT_REGIONS = 2;

/** The field of the sections: regions of sketches in the order the loft runs through them. */
const SECTIONS: SelectionField<'loft'> = regionsField({ label: 'loft.sections', hint: 'loft.sectionsHint' });

const SCOPE: SelectionField<'loft'> = scopeField();

/** The field of the start: one point of a sketch, which a new pick replaces; none for the kernel's default. */
const START: SelectionField<'loft'> = optionalNameField(
  { id: 'start', label: 'loft.start', hint: 'loft.startHint', kinds: ['sketchPoint'] },
  (spec) => spec.start,
  (spec, start) => ({ ...spec, start }),
);

/** Whether the parameters describe a loft the kernel can try to build. */
function complete(spec: LoftSpec): boolean {
  return spec.regions.length >= MIN_LOFT_REGIONS && operationComplete(spec.operation);
}

/**
 * The parameters of a new loft: the selected regions as the sections in the order they were selected, no start, and a
 * new body.
 *
 * # Preconditions
 * None.
 */
export function newLoft(state: AppState): LoftSpec {
  return {
    type: 'loft',
    regions: selectedRegions(state),
    start: null,
    operation: newOperation(state, 'newBody'),
  };
}

function LoftPage({ spec, awaiting, change }: FeaturePageProps<'loft'>) {
  const props = { spec, awaiting, change };
  return (
    <>
      <RegionsSection {...props} field={SECTIONS} title="loft.sections" />
      <Section title="loft.start" icon="loft">
        <SelectionBox field={START} spec={spec} change={change} />
      </Section>
      <OperationSection {...props} scope={SCOPE} />
    </>
  );
}

/** The loft feature in the registry. */
export const LOFT_FEATURE: FeatureModule<'loft'> = {
  kind: 'loft',
  icon: 'loft',
  label: 'token.Loft',
  fields: () => [SECTIONS, START, SCOPE],
  previewable: complete,
  previewModes: true,
  complete,
  Page: LoftPage,
  measures: null,
  commands: [
    command({
      id: 'loft',
      icon: 'loft',
      label: 'token.Loft',
      tip: 'tip.loft',
      enabled: inModel,
      run: ({ app, ui, state }) => openPage(app, ui, LOFT_FEATURE, newLoft(state), null),
    }),
  ],
  toolbar: ['loft'],
  treeMenu: [],
  placement: null,
  open: null,
};
