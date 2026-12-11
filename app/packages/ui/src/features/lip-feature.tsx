// The lip feature (Lip/Groove): a band of rim faces of solids along a chain of their edges raised by a height (a lip) or
// sunk by it (a groove), so that two halves of a housing mate. The edges picked form the chain, the faces picked are
// the rim the band lies on. Where the band ends, how the walls beside it follow and where steps stand the kernel
// decides.
import type { FeatureParameter, Revived } from '@purrametric/protocol';
import type { AppState } from '@purrametric/store';

import { command, hasBody, inModel } from '../commands/command';
import { withinRange } from './expression';
import { CheckField, ChoiceField, type ChoiceOption, MeasureField, Section, SelectionBox } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  ghostPreview,
  nameListField,
  ON_FEATURES_TAB,
  openPage,
  pickedSolid,
  selectedSolidEdges,
  selectedSolidFaces,
  type SpecOf,
} from './feature-module';

type LipSpec = SpecOf<'lip'>;

/** Whether the band rises or sinks. */
type Kind = LipSpec['kind'];

/** The width of the band of a new lip feature in millimetres: a lip that shows on a housing of usual size. */
export const DEFAULT_LIP_WIDTH = 1;

/** The height of a new lip, or the depth of a new groove, in millimetres: a lip that shows on a housing of usual size. */
export const DEFAULT_LIP_HEIGHT = 1;

/** The code of the error of a width or a height that is not above zero. */
const LENGTH_FAILURE = 'Parameter.LengthNotPositive';

/** The field of the edges of the chain; a pick toggles one. */
const EDGES = nameListField<LipSpec>(
  { id: 'edges', label: 'lip.edges', hint: 'lip.edgesHint', kinds: ['edge'] },
  (spec) => spec.edges,
  (spec, edges) => ({ ...spec, edges }),
);

/** The field of the rim faces, of solids only; a pick toggles one. */
const RIM = nameListField<LipSpec>(
  { id: 'rim', label: 'lip.rim', hint: 'lip.rimHint', kinds: ['face'] },
  (spec) => spec.rim,
  (spec, rim) => ({ ...spec, rim }),
  (hit, _, state) => (hit.kind === 'face' && pickedSolid(hit, state) !== null ? hit.name : null),
);

const KINDS: readonly ChoiceOption<Kind>[] = [
  { value: 'lip', label: 'lip.kind.lip' },
  { value: 'groove', label: 'lip.kind.groove' },
];

/** Whether the feature has an edge of a chain and a rim face. */
function complete(spec: LipSpec): boolean {
  return spec.edges.length > 0 && spec.rim.length > 0;
}

/**
 * The parameters of a new lip feature: the selected edges of solids as the chain, the selected faces of solids as the
 * rim, a lip of `DEFAULT_LIP_WIDTH` and `DEFAULT_LIP_HEIGHT` that propagates through smooth vertices.
 *
 * # Preconditions
 * None.
 */
export function newLip(state: AppState): LipSpec {
  return {
    type: 'lip',
    kind: 'lip',
    rim: selectedSolidFaces(state),
    edges: selectedSolidEdges(state),
    width: DEFAULT_LIP_WIDTH,
    height: DEFAULT_LIP_HEIGHT,
    propagate: true,
  };
}

function LipPage({ spec, failure, change }: FeaturePageProps<'lip'>) {
  // The failure names no field: a length is marked where its own value is not positive, as the other may have failed.
  const invalid = (length: number) => failure === LENGTH_FAILURE && !withinRange('positive', length);
  return (
    <Section title="lip.section" icon="lip">
      <SelectionBox field={EDGES} spec={spec} change={change} />
      <SelectionBox field={RIM} spec={spec} change={change} />
      <ChoiceField label="lip.kind" value={spec.kind} options={KINDS} change={(kind) => change({ ...spec, kind })} />
      <MeasureField
        label="lip.width"
        number={{ type: 'width' }}
        unit="length"
        value={spec.width}
        change={(width) => change({ ...spec, width })}
        invalid={invalid(spec.width)}
      />
      <MeasureField
        label={spec.kind === 'groove' ? 'lip.depth' : 'lip.height'}
        number={{ type: 'height' }}
        unit="length"
        value={spec.height}
        change={(height) => change({ ...spec, height })}
        invalid={invalid(spec.height)}
      />
      <CheckField
        label="lip.propagate"
        checked={spec.propagate}
        change={(propagate) => change({ ...spec, propagate })}
      />
    </Section>
  );
}

/** The numbers of a lip, in the order the kernel lists them: its height, then its width. */
const LIP_NUMBERS: readonly Revived<FeatureParameter>[] = [{ type: 'height' }, { type: 'width' }];

/** The lip feature in the registry. */
export const LIP_FEATURE: FeatureModule<'lip'> = {
  kind: 'lip',
  icon: 'lip',
  label: 'token.Lip',
  numbers: () => LIP_NUMBERS,
  fields: () => [EDGES, RIM],
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: LipPage,
  measures: null,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'lip',
      icon: 'lip',
      label: 'token.Lip',
      tip: 'tip.lip',
      enabled: (context) => inModel(context) && hasBody(context.state),
      run: ({ app, ui, state }) => openPage(app, ui, LIP_FEATURE, newLip(state), null),
    }),
  ],
  defaultPreview: ghostPreview,
  toolbar: ['lip'],
  group: 'modify',
  tabs: ON_FEATURES_TAB,
  treeMenu: [],
  placement: null,
  open: null,
};
