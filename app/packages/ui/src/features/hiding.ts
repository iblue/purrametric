// Hiding what a feature shows of its own in the 3D view: the sketch of a sketch feature, the construction plane of a
// plane feature, the construction point of a point feature, the construction curve of a curve feature (a helix, a
// projection of curves, an Edit Curve). The modules of those kinds take their commands to hide and show the selected feature from
// here, so that they act alike; hiding regenerates nothing.
import { type AppState, selectedFeature } from '@purrametric/store';

import { type Command, command, type CommandContext, inModel } from '../commands/command';
import type { MessageKey } from '../i18n/i18n';
import type { FeatureKind } from './feature-module';

/** The kinds of features whose own object can be hidden; the kernel refuses to hide any other. */
export type HideableKind = Extract<
  FeatureKind,
  'sketch' | 'spatialSketch' | 'surfaceSketch' | 'plane' | 'point' | 'helix' | 'projectCurve' | 'editCurve'
>;

/** The id and the texts of a command to hide or to show. */
export interface HideTexts {
  readonly id: string;
  readonly label: MessageKey;
  readonly tip: MessageKey;
}

/**
 * The kinds of sketch features, in a plane, in space and on Faces, which the commands of a sketch edit, hide and show
 * alike.
 */
export const SKETCH_KINDS: readonly HideableKind[] = ['sketch', 'spatialSketch', 'surfaceSketch'];

/**
 * The kinds of curve features, a helix, a projection of curves and an Edit Curve, which one pair of commands hides and
 * shows alike: each puts one construction curve into the model.
 */
export const CURVE_KINDS: readonly HideableKind[] = ['helix', 'projectCurve', 'editCurve'];

/** The selected feature if it is of one of the kinds. */
export function selectedOfKinds(state: AppState, kinds: readonly HideableKind[]) {
  const feature = selectedFeature(state)?.feature;
  return feature !== undefined && kinds.some((kind) => kind === feature.spec.type) ? feature : null;
}

/** Whether the selected feature is of one of the kinds and hidden as `hidden` says. */
function selectedHidden(context: CommandContext, kinds: readonly HideableKind[], hidden: boolean): boolean {
  return inModel(context) && selectedOfKinds(context.state, kinds)?.hidden === hidden;
}

/**
 * The commands that hide the selected feature of one of the kinds (enabled while it is shown) and show it again
 * (enabled while it is hidden), in this order.
 *
 * # Preconditions
 * None.
 */
export function hideCommands(kinds: readonly HideableKind[], hide: HideTexts, show: HideTexts): readonly Command[] {
  return ([true, false] as const).map((hidden) => {
    const texts = hidden ? hide : show;
    return command({
      ...texts,
      icon: hidden ? 'hide' : 'show',
      enabled: (context) => selectedHidden(context, kinds, !hidden),
      run({ app, state }) {
        const feature = selectedOfKinds(state, kinds);
        if (feature) {
          void app.actions.edit({ type: 'hide', feature: feature.name, hidden });
        }
      },
    });
  });
}
