// The point feature: a construction point on an edge or a curve of a sketch, at a share of its length from its start.
// Its commands (a new point, hide or show it) and how it is placed on a curve from the context menu.
import type { FeatureParameter, Revived } from '@purrametric/protocol';
import type { AppState } from '@purrametric/store';

import { command, inModel } from '../commands/command';
import { MeasureField, Section, SelectionBox } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  ghostPreview,
  openPage,
  type PickedItem,
  type PickedObject,
  type SelectionField,
  type SpecOf,
  ON_BOTH_TABS,
} from './feature-module';
import { hideCommands, ofKinds } from './hiding';

type PointSpec = SpecOf<'point'>;

/** The share of the length a new point lies at: the middle of its curve, the most usual place of such a point. */
export const DEFAULT_POINT_SHARE = 0.5;

/** The curve a picked object stands for: an edge or a curve of a sketch by its name; none for any other object. */
function pickedCurve(on: PickedObject): number | null {
  return on.kind === 'edge' || on.kind === 'sketchCurve' ? on.name : null;
}

/** The parameters with the curve `curve`, none until picked. */
function withCurve(spec: PointSpec, curve: number | null): PointSpec {
  return { ...spec, definition: { ...spec.definition, curve } };
}

/** The field of the curve the point lies on: one item, which a new pick replaces. */
const CURVE: SelectionField<'point'> = {
  id: 'curve',
  label: 'point.curve',
  hint: 'point.curveHint',
  kinds: ['edge', 'sketchCurve', 'curve'],
  items({ definition }): readonly PickedItem[] {
    return definition.curve === null ? [] : [{ kind: 'name', name: definition.curve }];
  },
  pick(spec, hit) {
    const curve = pickedCurve(hit);
    return curve === null ? null : withCurve(spec, curve);
  },
  remove: (spec) => withCurve(spec, null),
  renamed: (spec, rename) => (spec.definition.curve === null ? spec : withCurve(spec, rename(spec.definition.curve))),
};

/**
 * Whether the parameters can make a point as far as the page sees: its curve is picked. Whether the object has a curve
 * is the kernel's decision.
 *
 * # Preconditions
 * None.
 */
export function pointComplete({ definition }: PointSpec): boolean {
  return definition.curve !== null;
}

/**
 * The parameters of a new point in the middle of its curve: on `on` if it is an edge or a curve of a sketch (e.g. what a
 * context menu was opened on), else awaiting its curve.
 *
 * # Preconditions
 * None.
 */
export function newPoint(on: PickedObject | null = null): PointSpec {
  const curve = on === null ? null : pickedCurve(on);
  return { type: 'point', definition: { type: 'onCurve', curve, share: DEFAULT_POINT_SHARE } };
}

function PointPage({ spec, change }: FeaturePageProps<'point'>) {
  const { definition } = spec;
  return (
    <Section title="point.definitionSection" icon="point">
      <SelectionBox field={CURVE} spec={spec} change={change} />
      <MeasureField
        label="point.share"
        number={{ type: 'share' }}
        unit="percent"
        range="share"
        value={definition.share}
        change={(share) => change({ ...spec, definition: { ...definition, share } })}
      />
    </Section>
  );
}

/** The numbers of a construction point: the share of the length of its curve. */
const POINT_NUMBERS: readonly Revived<FeatureParameter>[] = [{ type: 'share' }];

/** The point feature in the registry. */
export const POINT_FEATURE: FeatureModule<'point'> = {
  kind: 'point',
  icon: 'point',
  label: 'token.ConstructionPoint',
  numbers: () => POINT_NUMBERS,
  fields: () => [CURVE],
  previewable: pointComplete,
  // A point has a point to show once its curve is picked.
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete: pointComplete,
  Page: PointPage,
  measures: null,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'constructionPoint',
      icon: 'point',
      label: 'token.ConstructionPoint',
      tip: 'tip.constructionPoint',
      enabled: inModel,
      run: ({ app, ui, uiState }) => openPage(app, ui, POINT_FEATURE, newPoint(uiState.menu?.target ?? null), null),
    }),
    ...hideCommands(
      ofKinds(['point']),
      { id: 'hidePoint', label: 'command.hidePoint', tip: 'tip.hidePoint' },
      { id: 'showPoint', label: 'command.showPoint', tip: 'tip.showPoint' },
    ),
  ],
  defaultPreview: ghostPreview,
  toolbar: ['constructionPoint'],
  group: 'reference',
  tabs: ON_BOTH_TABS,
  treeMenu: ['hidePoint', 'showPoint'],
  placement: {
    command: 'constructionPoint',
    spec: (_state: AppState, on) => (pickedCurve(on) === null ? null : newPoint(on)),
  },
  open: null,
};
