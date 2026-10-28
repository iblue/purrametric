// The sketch feature: where a sketch lies (a base plane or a planar face) and from which side it looks at its plane,
// its commands (a new sketch, edit the sketch of a feature, hide or show it), and how it opens: an existing sketch
// opens in the sketcher, which edits its content; its page edits only where it lies.
import type { NameId } from '@purrametric/protocol';
import { type App, type AppState, selectedFeature } from '@purrametric/store';
import type { StoreApi } from 'zustand/vanilla';

import { command, type CommandContext, inModel, key } from '../commands/command';
import type { UiState } from '../ui-store';
import { CheckField, SelectionBox, Section } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  openPage,
  type PickedObject,
  type SelectionField,
  type SpecOf,
} from './feature-module';

type SketchSpec = SpecOf<'sketch'>;

/** The plane a new sketch lies on when nothing is selected: Top, the ground plane of most parts. */
export const DEFAULT_SKETCH_PLANE = 'Top';

/** The field of the placement: one base plane or one face. */
const PLACEMENT: SelectionField<'sketch'> = {
  id: 'placement',
  label: 'sketch.placement',
  hint: 'sketch.placementHint',
  kinds: ['basePlane', 'face'],
  items(spec) {
    const { placement } = spec;
    return placement.type === 'base'
      ? [{ kind: 'basePlane', plane: placement.plane }]
      : [{ kind: 'name', name: placement.face }];
  },
  pick(spec, hit) {
    if (hit.kind === 'basePlane') {
      return { ...spec, placement: { type: 'base', plane: hit.plane } };
    }
    return hit.kind === 'face' ? { ...spec, placement: { type: 'onFace', face: hit.name } } : null;
  },
  // The placement cannot be empty: removing it falls back to the default plane.
  remove: (spec) => ({ ...spec, placement: { type: 'base', plane: DEFAULT_SKETCH_PLANE } }),
  renamed: (spec, rename) =>
    spec.placement.type === 'onFace'
      ? { ...spec, placement: { type: 'onFace', face: rename(spec.placement.face) } }
      : spec,
};

/**
 * Whether a sketch can be placed on an object of the main view: a base plane, or a face the kernel reports as planar.
 *
 * # Cost
 * O(1).
 */
export function canSketchOn(state: AppState, on: PickedObject): boolean {
  return on.kind === 'basePlane' || (on.kind === 'face' && (state.views.Main.faces.get(on.name)?.planar ?? false));
}

/**
 * The parameters of a new sketch: on `on` if it is a base plane or a face (e.g. what a context menu was opened on),
 * else on the selected face if exactly one face is selected, else on the default plane. Whether the face is planar is
 * the kernel's decision; it reports `NotPlanarFace` otherwise.
 *
 * # Preconditions
 * None.
 */
export function newSketch(state: AppState, on: PickedObject | null = null): SketchSpec {
  if (on?.kind === 'basePlane') {
    return { type: 'sketch', placement: { type: 'base', plane: on.plane }, flip: false };
  }
  if (on?.kind === 'face') {
    return { type: 'sketch', placement: { type: 'onFace', face: on.name }, flip: false };
  }
  const [face] = state.selection;
  if (state.selection.length === 1 && face !== undefined && state.views.Main.faces.has(face)) {
    return { type: 'sketch', placement: { type: 'onFace', face }, flip: false };
  }
  return { type: 'sketch', placement: { type: 'base', plane: DEFAULT_SKETCH_PLANE }, flip: false };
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

/** Whether the selected feature is a sketch, hidden as `hidden` says. */
function selectedSketchHidden(context: CommandContext, hidden: boolean): boolean {
  return inModel(context) && selectedSketch(context.state)?.hidden === hidden;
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
    ...([true, false] as const).map((hidden) =>
      command({
        id: hidden ? 'hideSketch' : 'showSketch',
        icon: hidden ? 'hide' : 'show',
        label: hidden ? 'command.hideSketch' : 'command.showSketch',
        tip: hidden ? 'tip.hideSketch' : 'tip.showSketch',
        enabled: (context) => selectedSketchHidden(context, !hidden),
        run({ app, state }) {
          const sketch = selectedSketch(state);
          if (sketch) {
            void app.actions.edit({ type: 'hideSketch', feature: sketch.name, hidden });
          }
        },
      }),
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
