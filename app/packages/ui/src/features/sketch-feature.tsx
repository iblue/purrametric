// The sketch feature: where a sketch lies (a base plane, a planar face or a construction plane) and from which side it
// looks at its plane, its commands (a new sketch, edit the sketch of a feature or a copy of one, hide or show it), and
// how it opens: an existing sketch opens in the sketcher, which edits its content; its page edits only where it lies.
import type { NameId } from '@purrametric/protocol';
import type { App, AppState } from '@purrametric/store';
import type { StoreApi } from 'zustand/vanilla';

import { command, inModel, shift } from '../commands/command';
import type { UiState } from '../ui-store';
import { CheckField, SelectionBox, Section } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  ghostPreview,
  noNumbers,
  ON_BOTH_TABS,
  openPage,
  type PickedObject,
  type SpecOf,
} from './feature-module';
import { editsSketch, hideCommands, selectedOf, showsSketch } from './hiding';
import { canStandOn, planeChoiceField, startingChoice } from './plane-choice';

type SketchSpec = SpecOf<'sketch'>;

/** The field of the placement: one base plane, face or construction plane. */
const PLACEMENT = planeChoiceField<SketchSpec>(
  { id: 'placement', label: 'sketch.placement' },
  (spec) => spec.placement,
  (spec, placement) => ({ ...spec, placement }),
);

/**
 * The parameters of a new sketch: on `on` if it is a base plane, a face or a construction plane (e.g. what a context
 * menu was opened on), else on the one selected face or construction plane, else on the default plane. Whether a face
 * is planar is the kernel's decision; it reports `NotPlanarFace` otherwise.
 *
 * # Preconditions
 * None.
 */
export function newSketch(state: AppState, on: PickedObject | null = null): SketchSpec {
  return { type: 'sketch', placement: startingChoice(state, on), flip: false };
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
 * Opens the sketch of a feature in the sketcher, with the select tool.
 *
 * # Preconditions
 * The sketcher edits the sketch of `feature` (see `editsSketch`); no page or sketch is open.
 */
export function openSketcher(app: App, ui: StoreApi<UiState>, feature: NameId): void {
  ui.setState({ sketchTool: 'select', unwrapped: null });
  void app.actions.openSketch(feature);
}

/** The sketch feature in the registry. */
export const SKETCH_FEATURE: FeatureModule<'sketch'> = {
  kind: 'sketch',
  icon: 'sketch',
  label: 'token.Sketch',
  numbers: noNumbers,
  fields: () => [PLACEMENT],
  // A sketch's geometry comes from its content, which the page does not change; there is nothing to preview.
  previewable: () => false,
  previewModes: false,
  kernelDecides: false,
  focus: null,
  complete: () => true,
  Page: SketchPage,
  measures: null,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'sketch',
      icon: 'sketch',
      label: 'token.Sketch',
      tip: 'tip.sketch',
      shortcut: shift('s'),
      enabled: inModel,
      run: ({ app, ui, state, uiState }) =>
        openPage(app, ui, SKETCH_FEATURE, newSketch(state, uiState.menu?.target ?? null), null),
    }),
    command({
      id: 'editSketch',
      icon: 'sketch',
      label: 'command.editSketch',
      tip: 'tip.editSketch',
      enabled: (context) => inModel(context) && selectedOf(context.state, editsSketch) !== null,
      run({ app, ui, state }) {
        const sketch = selectedOf(state, editsSketch);
        if (sketch) {
          openSketcher(app, ui, sketch.name);
        }
      },
    }),
    ...hideCommands(
      showsSketch,
      { id: 'hideSketch', label: 'command.hideSketch', tip: 'tip.hideSketch' },
      { id: 'showSketch', label: 'command.showSketch', tip: 'tip.showSketch' },
    ),
  ],
  defaultPreview: ghostPreview,
  toolbar: ['sketch'],
  group: 'sketches',
  tabs: ON_BOTH_TABS,
  treeMenu: ['editSketch', 'transformSketch', 'copySketch', 'hideSketch', 'showSketch'],
  placement: {
    command: 'sketch',
    spec: (state, on) => (canStandOn(state, on) ? newSketch(state, on) : null),
  },
  open: openSketcher,
};
