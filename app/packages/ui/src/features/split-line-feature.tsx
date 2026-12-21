// The split line feature: the faces of a Surface Sketch, or of a copy on Faces, split along its curves, into the pieces
// its regions are on the faces. The sketch is picked in the tree, or by one of its curves or regions in the 3D view.
import type { NameId } from '@purrametric/protocol';
import { type AppState, liesOnFaces } from '@purrametric/store';

import { command, inModel } from '../commands/command';
import { Section, SelectionBox } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  fullPreview,
  noNumbers,
  ON_BOTH_TABS,
  openPage,
  optionalNameField,
  type PickedObject,
  type SpecOf,
} from './feature-module';
import { pickedSketch, selectedOf, showsSketch } from './hiding';

type SplitLineSpec = SpecOf<'splitLine'>;

/**
 * The sketch on Faces a pick stands for (see `pickedSketch` and `liesOnFaces`): a Surface Sketch, or a copy on Faces;
 * none for anything else, and for a sketch in a plane or in space.
 *
 * # Cost
 * O(features · Transform Sketches), and O(curves or regions of the view's sketches) for a pick in the view.
 */
export function pickedSurfaceSketch(hit: PickedObject, state: AppState): NameId | null {
  const sketch = pickedSketch(hit, state);
  return sketch !== null && liesOnFaces(state.part?.features ?? [], sketch) ? sketch : null;
}

/** The field of the sketch: one sketch on Faces, picked in the tree or by one of its curves or regions. */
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
 * The parameters of a new split line: along the selected sketch on Faces, else awaiting its sketch.
 *
 * # Preconditions
 * None.
 */
export function newSplitLine(state: AppState): SplitLineSpec {
  const selected = selectedOf(state, showsSketch);
  const sketch = selected === null ? null : pickedSurfaceSketch({ kind: 'feature', name: selected.name }, state);
  return { type: 'splitLine', sketch };
}

/**
 * Whether the part has a sketch on Faces to split along.
 *
 * # Cost
 * O(features · Transform Sketches).
 */
export function hasSurfaceSketch(state: AppState): boolean {
  const features = state.part?.features ?? [];
  return features.some(({ name, spec }) => showsSketch(spec) && liesOnFaces(features, name));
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
  numbers: noNumbers,
  fields: () => [SKETCH],
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: SplitLinePage,
  measures: null,
  markers: null,
  manipulator: null,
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
  group: 'combine',
  tabs: ON_BOTH_TABS,
  treeMenu: [],
  placement: null,
  open: null,
};
