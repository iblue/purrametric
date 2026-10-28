// The sweep feature: regions of a sketch swept along a path of lines and arcs of one sketch, which begins in the plane
// of the regions, and what happens to the bodies (a new body, added to, removed from or intersected with bodies of a
// scope).
import type { NameId } from '@purrametric/protocol';
import { type AppState, viewObjects } from '@purrametric/store';

import { command, inModel } from '../commands/command';
import { Section, SelectionBox } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  nameItems,
  openPage,
  type SelectionField,
  type SpecOf,
  toggled,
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

type SweepSpec = SpecOf<'sweep'>;

/**
 * Whether an object of the main view can be part of a path: a line or an arc (or a circle) of a sketch.
 *
 * # Preconditions
 * None.
 */
export function isPathCurve(state: AppState, name: NameId): boolean {
  const object = viewObjects(state.views.Main).get(name);
  return object?.kind === 'sketchCurve' && (object.curve === 'line' || object.curve === 'circle');
}

const REGIONS: SelectionField<'sweep'> = regionsField();

const SCOPE: SelectionField<'sweep'> = scopeField();

/** The field of the path: lines and arcs of a sketch, in any order; the kernel chains them. */
const PATH: SelectionField<'sweep'> = {
  id: 'path',
  label: 'sweep.path',
  hint: 'sweep.pathHint',
  kinds: ['sketchCurve'],
  items: (spec) => nameItems(spec.path),
  pick: (spec, hit, state) =>
    hit.kind !== 'basePlane' && isPathCurve(state, hit.name) ? { ...spec, path: toggled(spec.path, hit.name) } : null,
  remove: (spec, item) => (item.kind === 'name' ? { ...spec, path: spec.path.filter((p) => p !== item.name) } : spec),
  renamed: (spec, rename) => ({ ...spec, path: spec.path.map(rename) }),
};

/** Whether the parameters describe a sweep the kernel can build. */
function complete(spec: SweepSpec): boolean {
  return spec.regions.length > 0 && spec.path.length > 0 && operationComplete(spec.operation);
}

/**
 * The parameters of a new sweep: the selected regions, the selected lines and arcs of sketches as the path, and a new
 * body.
 *
 * # Preconditions
 * None.
 */
export function newSweep(state: AppState): SweepSpec {
  return {
    type: 'sweep',
    regions: selectedRegions(state),
    path: state.selection.filter((name) => isPathCurve(state, name)),
    operation: newOperation(state, 'newBody'),
  };
}

function SweepPage({ spec, awaiting, change }: FeaturePageProps<'sweep'>) {
  const props = { spec, awaiting, change };
  return (
    <>
      <RegionsSection {...props} field={REGIONS} />
      <Section title="sweep.pathSection" icon="sweep">
        <SelectionBox field={PATH} spec={spec} change={change} />
      </Section>
      <OperationSection {...props} scope={SCOPE} />
    </>
  );
}

/** The sweep feature in the registry. */
export const SWEEP_FEATURE: FeatureModule<'sweep'> = {
  kind: 'sweep',
  icon: 'sweep',
  label: 'feature.sweep',
  fields: () => [REGIONS, PATH, SCOPE],
  previewable: complete,
  complete,
  Page: SweepPage,
  measures: null,
  commands: [
    command({
      id: 'sweep',
      icon: 'sweep',
      label: 'command.sweep',
      tip: 'tip.sweep',
      enabled: inModel,
      run: ({ app, ui, state }) => openPage(app, ui, SWEEP_FEATURE, newSweep(state), null),
    }),
  ],
  toolbar: ['sweep'],
  treeMenu: [],
  placement: null,
  open: null,
};
