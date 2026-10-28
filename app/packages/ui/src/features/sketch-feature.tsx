// The sketch feature: where a sketch lies (a base plane, a planar face or a construction plane) and from which side it
// looks at its plane, its commands (a new sketch, edit the sketch of a feature, hide or show it), and how it opens: an
// existing sketch opens in the sketcher, which edits its content; its page edits only where it lies.
import type { NameId } from '@purrametric/protocol';
import { type App, type AppState, selectedFeature } from '@purrametric/store';
import type { StoreApi } from 'zustand/vanilla';

import { command, inModel, key } from '../commands/command';
import type { UiState } from '../ui-store';
import { CheckField, SelectionBox, Section } from './fields';
import { type FeatureModule, type FeaturePageProps, openPage, type PickedObject, type SpecOf } from './feature-module';
import { hideCommands } from './hiding';
import { canStandOn, DEFAULT_PLANE_CHOICE, pickedChoice, planeChoiceField, selectedChoice } from './plane-choice';

type SketchSpec = SpecOf<'sketch'>;

/** The field of the placement: one base plane, face or construction plane. */
const PLACEMENT = planeChoiceField<SketchSpec>(
  { id: 'placement', label: 'sketch.placement', hint: 'sketch.placementHint' },
  (spec) => spec.placement,
  (spec, placement) => ({ ...spec, placement }),
);

/**
 * Whether a sketch can be placed on an object of the main view: a base plane, a face the kernel reports as planar, or
 * a construction plane (see `canStandOn`).
 *
 * # Cost
 * That of `canStandOn`.
 */
export function canSketchOn(state: AppState, on: PickedObject): boolean {
  return canStandOn(state, on);
}

/**
 * The parameters of a new sketch: on `on` if it is a base plane, a face or a construction plane (e.g. what a context
 * menu was opened on), else on the one selected face or construction plane, else on the default plane. Whether a face
 * is planar is the kernel's decision; it reports `NotPlanarFace` otherwise.
 *
 * # Preconditions
 * None.
 */
export function newSketch(state: AppState, on: PickedObject | null = null): SketchSpec {
  const placement = (on === null ? null : pickedChoice(on)) ?? selectedChoice(state) ?? DEFAULT_PLANE_CHOICE;
  return { type: 'sketch', placement, flip: false };
}

function SketchPage({ spec, change }: FeaturePageProps<'sketch'>) {
  return (
    <Section title="sketch.placementSection" icon="plane">
      <SelectionBox field={PLACEMENT} spec={spec} change={change} />
      <CheckField label="sketch.flip" checked={spec.flip} change={(flip) => change({ ...spec, flip })} />
    </Section>
  );
}

/**
 * Opens a sketch feature in the sketcher, with the select tool.
 *
 * # Preconditions
 * `feature` is a sketch feature of the part; no page or sketch is open.
 */
export function openSketcher(app: App, ui: StoreApi<UiState>, feature: NameId): void {
  ui.setState({ sketchTool: 'select' });
  void app.actions.openSketch(feature);
}

/** The selected feature if it is a sketch. */
function selectedSketch(state: AppState) {
  const feature = selectedFeature(state)?.feature;
  return feature?.spec.type === 'sketch' ? feature : null;
}

/** The sketch feature in the registry. */
export const SKETCH_FEATURE: FeatureModule<'sketch'> = {
  kind: 'sketch',
  icon: 'sketch',
  label: 'feature.sketch',
  fields: () => [PLACEMENT],
  // A sketch's geometry comes from its content, which the page does not change; there is nothing to preview.
  previewable: () => false,
  complete: () => true,
  Page: SketchPage,
  measures: null,
  commands: [
    command({
      id: 'sketch',
      icon: 'sketch',
      label: 'command.sketch',
      tip: 'tip.sketch',
      shortcut: key('s'),
      enabled: inModel,
      run: ({ app, ui, state, uiState }) =>
        openPage(app, ui, SKETCH_FEATURE, newSketch(state, uiState.menu?.target ?? null), null),
    }),
    command({
      id: 'editSketch',
      icon: 'sketch',
      label: 'command.editSketch',
      tip: 'tip.editSketch',
      enabled: (context) => inModel(context) && selectedSketch(context.state) !== null,
      run({ app, ui, state }) {
        const sketch = selectedSketch(state);
        if (sketch) {
          openSketcher(app, ui, sketch.name);
        }
      },
    }),
    ...hideCommands(
      'sketch',
      { id: 'hideSketch', label: 'command.hideSketch', tip: 'tip.hideSketch' },
      { id: 'showSketch', label: 'command.showSketch', tip: 'tip.showSketch' },
    ),
  ],
  toolbar: ['sketch'],
  treeMenu: ['editSketch', 'hideSketch', 'showSketch'],
  placement: {
    command: 'sketch',
    spec: (state, on) => (canSketchOn(state, on) ? newSketch(state, on) : null),
  },
  open: openSketcher,
};
