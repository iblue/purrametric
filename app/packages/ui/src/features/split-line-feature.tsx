// The split line feature: the faces of a Surface Sketch split along its curves, into the pieces its regions are on the
// faces. The sketch is picked in the tree, or by one of its curves or regions in the 3D view.
import type { NameId } from '@purrametric/protocol';
import { type AppState, inputView, sketchOfCurve, sketchOfRegion } from '@purrametric/store';

import { command, inModel } from '../commands/command';
import { Section, SelectionBox } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  fullPreview,
  ON_BOTH_TABS,
  openPage,
  optionalNameField,
  type PickedObject,
  type SpecOf,
} from './feature-module';
import { selectedOfKinds } from './hiding';

type SplitLineSpec = SpecOf<'splitLine'>;

/**
 * Whether the feature `name` of the part is a Surface Sketch.
 *
 * # Cost
 * O(features).
 */
function isSurfaceSketch(state: AppState, name: NameId): boolean {
  return (
    state.part?.features.some((feature) => feature.name === name && feature.spec.type === 'surfaceSketch') ?? false
  );
}

/**
 * The Surface Sketch a pick stands for: the sketch picked in the tree, or the sketch of a curve or a region picked in
 * the 3D view; none for anything else, and for a sketch that is not a Surface Sketch.
 *
 * # Cost
 * O(features), and O(curves or regions of the view's sketches) for a pick in the view.
 */
export function pickedSurfaceSketch(hit: PickedObject, state: AppState): NameId | null {
  const view = inputView(state);
  let sketch: NameId | null = null;
  if (hit.kind === 'feature') {
    sketch = hit.name;
  } else if (hit.kind === 'sketchCurve') {
    sketch = sketchOfCurve(view, hit.name);
  } else if (hit.kind === 'region') {
    sketch = sketchOfRegion(view, hit.name);
  }
  return sketch !== null && isSurfaceSketch(state, sketch) ? sketch : null;
}

/** The field of the sketch: one Surface Sketch, picked in the tree or by one of its curves or regions. */
const SKETCH = optionalNameField<SplitLineSpec>(
  { id: 'sketch', label: 'splitLine.sketch', hint: 'splitLine.sketchHint', kinds: ['sketchCurve', 'region'] },
  (spec) => spec.sketch,
  (spec, sketch) => ({ ...spec, sketch }),
  (hit, _, state) => pickedSurfaceSketch(hit, state),
);

/** Whether the feature has its sketch. */
export function complete(spec: SplitLineSpec): boolean {
  return spec.sketch !== null;
}

/**
 * The parameters of a new split line: along the selected Surface Sketch, else awaiting its sketch.
 *
 * # Preconditions
 * None.
 */
export function newSplitLine(state: AppState): SplitLineSpec {
  return { type: 'splitLine', sketch: selectedOfKinds(state, ['surfaceSketch'])?.name ?? null };
}

/**
 * Whether the part has a Surface Sketch to split along.
 *
 * # Cost
 * O(features).
 */
export function hasSurfaceSketch(state: AppState): boolean {
  return state.part?.features.some((feature) => feature.spec.type === 'surfaceSketch') ?? false;
}

function SplitLinePage({ spec, change }: FeaturePageProps<'splitLine'>) {
  return (
    <Section title="splitLine.section" icon="splitLine">
      <SelectionBox field={SKETCH} spec={spec} change={change} />
    </Section>
  );
}

/** The split line feature in the registry. */
export const SPLIT_LINE_FEATURE: FeatureModule<'splitLine'> = {
  kind: 'splitLine',
  icon: 'splitLine',
  label: 'token.SplitLine',
  fields: () => [SKETCH],
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: SplitLinePage,
  measures: null,
  markers: null,
  commands: [
    command({
      id: 'splitLine',
      icon: 'splitLine',
      label: 'token.SplitLine',
      tip: 'tip.splitLine',
      enabled: (context) => inModel(context) && hasSurfaceSketch(context.state),
      run: ({ app, ui, state }) => openPage(app, ui, SPLIT_LINE_FEATURE, newSplitLine(state), null),
    }),
  ],
  defaultPreview: fullPreview,
  toolbar: ['splitLine'],
  tabs: ON_BOTH_TABS,
  treeMenu: [],
  placement: null,
  open: null,
};
