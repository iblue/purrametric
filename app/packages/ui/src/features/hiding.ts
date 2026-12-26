// Hiding what a feature shows of its own in the 3D view: the sketch of a sketch feature or of a Transform Sketch that
// makes a copy, the construction plane of a plane feature, the construction point of a point feature, the
// construction curve of a curve feature (a helix, a projection of curves, an Edit Curve). The modules of those kinds
// take their commands to hide and show the selected feature from here, so that they act alike; hiding regenerates
// nothing.
import type { FeatureEdit, FeatureSpec, FeatureView, NameId, Revived } from '@purrametric/protocol';
import {
  type AppState,
  inputView,
  selectedFeature,
  selectedFeatures,
  sketchOfCurve,
  sketchOfRegion,
} from '@purrametric/store';

import { type Command, command, type CommandContext, inModel } from '../commands/command';
import type { MessageKey } from '../i18n/i18n';
import type { FeatureKind, PickedObject } from './feature-module';

/**
 * The kinds of features whose own object can be hidden; the kernel refuses to hide any other, and a Transform Sketch
 * that moves its sketch (see `showsSketch`).
 */
export type HideableKind = Extract<
  FeatureKind,
  | 'sketch'
  | 'spatialSketch'
  | 'surfaceSketch'
  | 'transformSketch'
  | 'plane'
  | 'point'
  | 'helix'
  | 'projectCurve'
  | 'editCurve'
>;

/** Whether a command acts on a feature with the parameters `spec`. */
export type FeatureTest = (spec: Revived<FeatureSpec>) => boolean;

/** The id and the texts of a command to hide or to show. */
export interface HideTexts {
  readonly id: string;
  readonly label: MessageKey;
  readonly tip: MessageKey;
}

/** The test of the features of one of the kinds. */
export function ofKinds(kinds: readonly HideableKind[]): FeatureTest {
  return (spec) => kinds.some((kind) => kind === spec.type);
}

/** The kinds of sketch features, in a plane, in space and on Faces, which the commands of a sketch act on alike. */
export const SKETCH_KINDS: readonly HideableKind[] = ['sketch', 'spatialSketch', 'surfaceSketch'];

/**
 * Whether a feature with the parameters `spec` puts a sketch of its own into the model, which the commands of a sketch
 * hide, show and copy: a sketch feature, or a Transform Sketch that makes a copy or a linked copy (one that moves its
 * sketch shows that sketch, which is its source's).
 */
export function showsSketch(spec: Revived<FeatureSpec>): boolean {
  return spec.type === 'transformSketch' ? spec.result !== 'move' : ofKinds(SKETCH_KINDS)(spec);
}

/**
 * Whether the sketcher edits the sketch of a feature with the parameters `spec`: a sketch feature, or a Transform
 * Sketch that makes a copy. A linked copy shows its source's sketch, which is edited there.
 */
export function editsSketch(spec: Revived<FeatureSpec>): boolean {
  return spec.type === 'transformSketch' ? spec.result === 'copy' : ofKinds(SKETCH_KINDS)(spec);
}

/**
 * The feature `name` of the part if it puts a sketch of its own into the model (see `showsSketch`), else none.
 *
 * # Cost
 * O(features).
 */
export function sketchFeature(state: Pick<AppState, 'part'>, name: NameId): Revived<FeatureView> | null {
  const feature = state.part?.features.find((candidate) => candidate.name === name);
  return feature !== undefined && showsSketch(feature.spec) ? feature : null;
}

/**
 * The sketch the user points at: a feature that puts a sketch into the model, picked in the tree, or the sketch of a
 * curve or a region picked in the 3D view; none for anything else.
 *
 * # Cost
 * O(curves and regions of the sketches of the view).
 */
export function pickedSketch(hit: PickedObject, state: AppState): NameId | null {
  if (hit.kind === 'feature') {
    return sketchFeature(state, hit.name)?.name ?? null;
  }
  if (hit.kind === 'sketchCurve') {
    return sketchOfCurve(inputView(state), hit.name);
  }
  return hit.kind === 'region' ? sketchOfRegion(inputView(state), hit.name) : null;
}

/**
 * The kinds of curve features, a helix, a projection of curves and an Edit Curve, which one pair of commands hides and
 * shows alike: each puts one construction curve into the model.
 */
export const CURVE_KINDS: readonly HideableKind[] = ['helix', 'projectCurve', 'editCurve'];

/** The selected feature if it passes `test`. */
export function selectedOf(state: AppState, test: FeatureTest) {
  const feature = selectedFeature(state)?.feature;
  return feature !== undefined && test(feature.spec) ? feature : null;
}

/** The selected feature if it is of one of the kinds. */
export function selectedOfKinds(state: AppState, kinds: readonly HideableKind[]) {
  return selectedOf(state, ofKinds(kinds));
}

/** The changes that hide or show the selected features that are not so already; none unless all of them pass `test`. */
function hiding(context: CommandContext, test: FeatureTest, hidden: boolean): readonly Revived<FeatureEdit>[] {
  const features = inModel(context) ? selectedFeatures(context.state) : [];
  if (!features.every((feature) => test(feature.spec))) {
    return [];
  }
  return features
    .filter((feature) => feature.hidden !== hidden)
    .map(({ name }) => ({ type: 'hide', feature: name, hidden }));
}

/**
 * The commands that hide the selected features, which all pass `test` (enabled while one is shown), and show them again
 * (enabled while one is hidden), in this order.
 *
 * # Preconditions
 * The kernel hides every feature that passes `test`.
 */
export function hideCommands(test: FeatureTest, hide: HideTexts, show: HideTexts): readonly Command[] {
  return ([true, false] as const).map((hidden) => {
    const texts = hidden ? hide : show;
    return command({
      ...texts,
      icon: hidden ? 'hide' : 'show',
      enabled: (context) => hiding(context, test, hidden).length > 0,
      run: (context) => void context.app.actions.editAll(hiding(context, test, hidden)),
    });
  });
}
