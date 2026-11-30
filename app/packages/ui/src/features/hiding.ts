// Hiding what a feature shows of its own in the 3D view: the sketch of a sketch feature, the construction plane of a
// plane feature, the construction point of a point feature, the construction curve of a helix. The modules of those
// kinds take their commands to hide and show the selected feature from here, so that they act alike; hiding
// regenerates nothing.
import { type AppState, selectedFeature } from '@purrametric/store';

import { type Command, command, type CommandContext, inModel } from '../commands/command';
import type { MessageKey } from '../i18n/i18n';
import type { FeatureKind } from './feature-module';

/** The kinds of features whose own object can be hidden; the kernel refuses to hide any other. */
export type HideableKind = Extract<FeatureKind, 'sketch' | 'spatialSketch' | 'plane' | 'point' | 'helix'>;

/** The id and the texts of a command to hide or to show. */
export interface HideTexts {
  readonly id: string;
  readonly label: MessageKey;
  readonly tip: MessageKey;
}

/** The selected feature if it is of the kind. */
export function selectedOfKind(state: AppState, kind: HideableKind) {
  const feature = selectedFeature(state)?.feature;
  return feature?.spec.type === kind ? feature : null;
}

/** Whether the selected feature is of the kind and hidden as `hidden` says. */
function selectedHidden(context: CommandContext, kind: HideableKind, hidden: boolean): boolean {
  return inModel(context) && selectedOfKind(context.state, kind)?.hidden === hidden;
}

/**
 * The commands that hide the selected feature of the kind (enabled while it is shown) and show it again (enabled while
 * it is hidden), in this order.
 *
 * # Preconditions
 * None.
 */
export function hideCommands(kind: HideableKind, hide: HideTexts, show: HideTexts): readonly Command[] {
  return ([true, false] as const).map((hidden) => {
    const texts = hidden ? hide : show;
    return command({
      ...texts,
      icon: hidden ? 'hide' : 'show',
      enabled: (context) => selectedHidden(context, kind, !hidden),
      run({ app, state }) {
        const feature = selectedOfKind(state, kind);
        if (feature) {
          void app.actions.edit({ type: 'hide', feature: feature.name, hidden });
        }
      },
    });
  });
}
