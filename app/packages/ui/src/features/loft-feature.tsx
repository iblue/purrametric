// The loft feature: regions of several sketches, one section per sketch in the order they are picked, lofted into a
// body through the sections; optionally the corner point of a section where the matching of the sections begins; the
// connections the user sets by dragging the connectors in the 3D view; optionally guides, curves of sketches or edges
// the side of the loft follows; and what happens to the body (a new body, added to, removed from or intersected with
// bodies of a scope).
import type { NameId } from '@purrametric/protocol';

import { command, inModel } from '../commands/command';
import { useTranslate, useUi, useUiContext } from '../context';
import { Icon } from '../icons';
import { CheckField, Section, SelectionBox, ValueRow } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  nameItems,
  nameListField,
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
  toolOperation,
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

/** Where a loft holds its operation: it builds solids alone. */
const OPERATION = toolOperation<SpecOf<'loft'>>();

const SCOPE: SelectionField<'loft'> = scopeField(OPERATION);

/** The field of the start: one point of a sketch, which a new pick replaces; none for the kernel's default. */
const START: SelectionField<'loft'> = optionalNameField(
  { id: 'start', label: 'loft.start', hint: 'loft.startHint', kinds: ['sketchPoint'] },
  (spec) => spec.start,
  (spec, start) => ({ ...spec, start }),
);

/**
 * The field of the guides: curves of sketches or edges of bodies, in any order; curves that touch each other form one
 * guide, a chain that meets the outer boundary of every section once; a pick toggles one curve. Which curves form a
 * guide and whether it meets the sections the kernel decides.
 */
const GUIDES: SelectionField<'loft'> = nameListField(
  { id: 'guides', label: 'loft.guides', hint: 'loft.guidesHint', kinds: ['sketchCurve', 'edge'] },
  (spec) => spec.guides,
  (spec, guides) => ({ ...spec, guides }),
);

/**
 * The field of the connections: the entities of their points, which the user sets by dragging the connectors in the 3D
 * view, not by picking. It lets nothing be picked and the page shows no box for it; it holds the names of the
 * connections like every name of the parameters, e.g. to keep the draft across a new session. Removing an entity drops
 * the connections with a point on it.
 */
export const CONNECTIONS: SelectionField<'loft'> = {
  id: 'connections',
  label: 'loft.connections',
  hint: 'loft.connectionsHint',
  kinds: [],
  items: (spec) => nameItems([...new Set(spec.connections.flatMap((c) => c.points.map((p) => p.entity)))]),
  pick: () => null,
  remove: (spec, item) =>
    item.kind === 'name'
      ? { ...spec, connections: spec.connections.filter((c) => !c.points.some((p) => p.entity === item.name)) }
      : spec,
  renamed: (spec, rename: (name: NameId) => NameId) => ({
    ...spec,
    connections: spec.connections.map((c) => ({ points: c.points.map((p) => ({ ...p, entity: rename(p.entity) })) })),
  }),
};

/** Whether the parameters describe a loft the kernel can try to build. */
function complete(spec: LoftSpec): boolean {
  return spec.regions.length >= MIN_LOFT_REGIONS && operationComplete(spec.operation);
}

/**
 * The parameters of a new loft: the selected regions as the sections in the order they were selected, no start, no
 * connections, no guides, and added to every body of the part, or a new body if it has none (see `newOperation`).
 *
 * # Preconditions
 * None.
 */
export function newLoft(state: AppState): LoftSpec {
  return {
    type: 'loft',
    regions: selectedRegions(state),
    start: null,
    connections: [],
    guides: [],
    operation: newOperation(state),
  };
}

/** Properties of the section of the connections. */
interface ConnectionsSectionProps {
  readonly spec: LoftSpec;
  readonly change: (spec: LoftSpec) => void;
}

/**
 * The connections: how many the user set by dragging connectors, whether the 3D view shows all connectors or only
 * those of the connections, and a button that removes all connections, so that the rules of the matching hold again.
 */
function ConnectionsSection({ spec, change }: ConnectionsSectionProps) {
  const t = useTranslate();
  const { ui } = useUiContext();
  const all = useUi((state) => state.allConnectors);
  return (
    <Section title="loft.connections" icon="loft">
      <div className="pm-note">{t('loft.connectionsHint')}</div>
      <ValueRow label="loft.connectionCount" value={String(spec.connections.length)} />
      <CheckField
        label="loft.allConnectors"
        checked={all}
        change={(checked) => ui.setState({ allConnectors: checked })}
      />
      <div className="pm-buttons">
        <button
          type="button"
          className="pm-btn"
          disabled={spec.connections.length === 0}
          onClick={() => change({ ...spec, connections: [] })}
        >
          <Icon name="trash" />
          {t('loft.resetConnections')}
        </button>
      </div>
    </Section>
  );
}

function LoftPage({ spec, awaiting, change }: FeaturePageProps<'loft'>) {
  const props = { spec, awaiting, change };
  return (
    <>
      <RegionsSection {...props} field={SECTIONS} title="loft.sections" />
      <Section title="loft.start" icon="loft">
        <SelectionBox field={START} spec={spec} change={change} />
      </Section>
      <Section title="loft.guides" icon="loft">
        <SelectionBox field={GUIDES} spec={spec} change={change} />
      </Section>
      <ConnectionsSection spec={spec} change={change} />
      <OperationSection {...props} scope={SCOPE} access={OPERATION} />
    </>
  );
}

/** The loft feature in the registry. */
export const LOFT_FEATURE: FeatureModule<'loft'> = {
  kind: 'loft',
  icon: 'loft',
  label: 'token.Loft',
  fields: () => [SECTIONS, START, GUIDES, SCOPE, CONNECTIONS],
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
