// The Subd feature: the bodies of the surface of a control cage, a solid where the cage closes and a sheet where it has
// a boundary. The cage is edited in a mode of its own, not on this page; the page holds the option of the feature, whether
// the faces of the bodies may reach across the edges of the cage.
import type { NameId } from '@purrametric/protocol';
import { type App, type AppState, makersOf, selectedFeature } from '@purrametric/store';
import type { StoreApi } from 'zustand/vanilla';

import { command, inModel } from '../commands/command';
import type { UiState } from '../ui-store';
import { ChoiceField, type ChoiceOption, Section } from './fields';
import { type FeatureModule, type FeaturePageProps, fullPreview, noNumbers, type SpecOf } from './feature-module';

type SubdSpec = SpecOf<'subd'>;

/** Which faces the bodies of the feature have: see `FeatureSpec.Subd` of the protocol. */
type Faces = SubdSpec['faces'];

const FACES: readonly ChoiceOption<Faces>[] = [
  { value: 'merged', label: 'subd.faces.merged' },
  { value: 'perCageFace', label: 'subd.faces.perCageFace' },
];

function SubdPage({ spec, change }: FeaturePageProps<'subd'>) {
  return (
    <Section title="subd.section" icon="subd">
      <ChoiceField
        label="subd.faces"
        value={spec.faces}
        options={FACES}
        change={(faces) => change({ ...spec, faces })}
      />
    </Section>
  );
}

/**
 * The owner of a cage represented by the selection. This is the selected feature itself or the maker of the selected
 * bodies and the objects of them; none for another selection and for objects of several features.
 *
 * # Cost
 * O(features + selected names · their name nodes).
 */
export function selectedSubdFeature(state: AppState): NameId | null {
  const subds = new Set(
    (state.part?.features ?? [])
      .filter((feature) => feature.spec.type === 'subd' || feature.optimizationCages !== undefined)
      .map((feature) => feature.name),
  );
  const own = selectedFeature(state);
  if (own !== null) {
    return subds.has(own.feature.name) ? own.feature.name : null;
  }
  const found = new Set<NameId>();
  for (const name of state.selection) {
    for (const maker of makersOf(state.names, name)) {
      if (subds.has(maker)) {
        found.add(maker);
      }
    }
  }
  const [only] = found;
  return found.size === 1 && only !== undefined ? only : null;
}

/**
 * Opens the main control cage in the SubD editor.
 *
 * # Preconditions
 * The feature owns a cage and no page or sketch is open.
 */
export function openCage(app: App, _ui: StoreApi<UiState>, feature: NameId): void {
  void app.actions.openSubd(feature);
}

/**
 * The Subd feature in the registry. Its cage is created and edited in the mode of the cage, which the tools of its tab
 * start and which Edit SubD opens on a feature or on one of its bodies; this page holds the option of the feature.
 */
export const SUBD_FEATURE: FeatureModule<'subd'> = {
  kind: 'subd',
  icon: 'subd',
  label: 'token.Subd',
  numbers: noNumbers,
  fields: () => [],
  previewable: () => true,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete: () => true,
  Page: SubdPage,
  measures: null,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'editSubd',
      icon: 'subd',
      label: 'command.editSubd',
      tip: 'tip.editSubd',
      enabled: (context) => inModel(context) && selectedSubdFeature(context.state) !== null,
      run({ app, ui, state }) {
        const feature = selectedSubdFeature(state);
        if (feature !== null) {
          openCage(app, ui, feature);
        }
      },
    }),
  ],
  defaultPreview: fullPreview,
  toolbar: [],
  group: null,
  tabs: [],
  treeMenu: ['editSubd'],
  placement: null,
  open: openCage,
};
