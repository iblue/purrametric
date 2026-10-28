// The plane feature: a construction plane parallel to a base plane, a planar face or another construction plane, at a
// distance along its normal (or against it), with the normal reversed if the user wants. Its commands (a new plane, hide or show it),
// its distance as a mark to drag in the 3D view, and how it is placed on a plane from the context menu.
import type { AppState } from '@purrametric/store';

import { command, inModel } from '../commands/command';
import { CheckField, MeasureField, Section, SelectionBox, ToggleButton } from './fields';
import {
  type FeatureMeasures,
  type FeatureModule,
  type FeaturePageProps,
  openPage,
  type PickedObject,
  type SpecOf,
} from './feature-module';
import { hideCommands } from './hiding';
import {
  canStandOn,
  type Choice,
  DEFAULT_PLANE_CHOICE,
  pickedChoice,
  planeChoiceField,
  selectedChoice,
} from './plane-choice';

type PlaneSpec = SpecOf<'plane'>;

/**
 * The distance of a new plane from its base in millimetres: apart from the base far enough to be told from it on a part
 * of usual size. The page takes only distances above 0, as every length field does; 0 would be the base itself.
 */
export const DEFAULT_PLANE_DISTANCE = 10;

/** The parameters with the base of the offset replaced. */
function withBase(spec: PlaneSpec, base: Choice): PlaneSpec {
  return { ...spec, definition: { ...spec.definition, base } };
}

/** The parameters with the distance of the offset replaced. */
function withDistance(spec: PlaneSpec, distance: number): PlaneSpec {
  return { ...spec, definition: { ...spec.definition, distance } };
}

/** The field of the base: one base plane, planar face or construction plane. */
const BASE = planeChoiceField<PlaneSpec>(
  { id: 'base', label: 'plane.base', hint: 'plane.baseHint' },
  (spec) => spec.definition.base,
  withBase,
);

/** The distance of a plane from its base, the one length the 3D view shows as a mark. */
export const PLANE_MEASURES: FeatureMeasures<PlaneSpec> = {
  unit: 'length',
  value: (spec, parameter) => (parameter.type === 'distance' ? spec.definition.distance : null),
  withValue: (spec, parameter, distance) => (parameter.type === 'distance' ? withDistance(spec, distance) : spec),
};

/**
 * The parameters of a new plane at the default distance: parallel to `on` if it is a base plane, a face or a
 * construction plane (e.g. what a context menu was opened on), else to the one selected face or construction plane,
 * else to the default plane. Whether a face is planar is the kernel's decision; it reports `NotPlanarFace` otherwise.
 *
 * # Preconditions
 * None.
 */
export function newPlane(state: AppState, on: PickedObject | null = null): PlaneSpec {
  const base = (on === null ? null : pickedChoice(on)) ?? selectedChoice(state) ?? DEFAULT_PLANE_CHOICE;
  const definition = { type: 'offset', base, distance: DEFAULT_PLANE_DISTANCE, reverse: false } as const;
  return { type: 'plane', definition, flip: false };
}

function PlanePage({ spec, change }: FeaturePageProps<'plane'>) {
  const { definition } = spec;
  // The button that reverses the offset stands in front of the distance, as the direction of an extrusion does.
  const direction = (
    <ToggleButton
      icon="flip"
      label="plane.reverse"
      pressed={definition.reverse}
      change={(reverse) => change({ ...spec, definition: { ...definition, reverse } })}
    />
  );
  return (
    <Section title="plane.offsetSection" icon="plane">
      <SelectionBox field={BASE} spec={spec} change={change} />
      <MeasureField
        label="plane.distance"
        unit="length"
        value={definition.distance}
        change={(distance) => change(withDistance(spec, distance))}
        leading={direction}
      />
      <CheckField label="plane.flip" checked={spec.flip} change={(flip) => change({ ...spec, flip })} />
    </Section>
  );
}

/** The plane feature in the registry. */
export const PLANE_FEATURE: FeatureModule<'plane'> = {
  kind: 'plane',
  icon: 'plane',
  label: 'feature.plane',
  fields: () => [BASE],
  previewable: () => true,
  // The base falls back to the default plane and the page passes only valid distances: the parameters are complete.
  complete: () => true,
  Page: PlanePage,
  measures: PLANE_MEASURES,
  commands: [
    command({
      id: 'plane',
      icon: 'plane',
      label: 'command.plane',
      tip: 'tip.plane',
      enabled: inModel,
      run: ({ app, ui, state, uiState }) =>
        openPage(app, ui, PLANE_FEATURE, newPlane(state, uiState.menu?.target ?? null), null),
    }),
    ...hideCommands(
      'plane',
      { id: 'hidePlane', label: 'command.hidePlane', tip: 'tip.hidePlane' },
      { id: 'showPlane', label: 'command.showPlane', tip: 'tip.showPlane' },
    ),
  ],
  toolbar: ['plane'],
  treeMenu: ['hidePlane', 'showPlane'],
  placement: {
    command: 'plane',
    spec: (state, on) => (canStandOn(state, on) ? newPlane(state, on) : null),
  },
  open: null,
};
