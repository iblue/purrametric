// How much of the cage follows the handle: the share of its motion every vertex would take in a drag of the selection with
// the softness set, which the kernel computes and the view shows by colour before anything is dragged. This asks for it
// when the selection, the cage or the softness changes and passes the answer on.
import type { App, SubdSelection } from '@purrametric/store';
import type { StoreApi } from 'zustand/vanilla';

import type { UiState } from '../../ui-store';
import { softSelectionOf } from './handle-settings';
import { showsHandle } from './manipulator-controller';

/** The share each vertex takes, by its number; the vertices that stay are not in it. */
export type Influence = ReadonlyMap<number, number>;

/**
 * Follows the open cage and the softness of the handle, and calls `changed` with the influence of the selection whenever
 * it is another: none while nothing is selected, nothing follows or another tool is chosen, at once; else what the
 * kernel answers. Until an answer comes the influence before it stays, so that the colours do not flicker; during a
 * preview nothing is asked, since the shares are those from before the drag.
 *
 * Returns what stops it.
 *
 * # Preconditions
 * The mode is `subd`.
 *
 * # Cost
 * One request per change of the selection, of the cage of the history or of the softness.
 */
export function followInfluence(
  app: App,
  ui: StoreApi<UiState>,
  changed: (influence: Influence | null) => void,
): () => void {
  let selection: SubdSelection | null = null;
  let cage: object | null = null;
  /** The softness last asked with, as text; none while no influence is shown. */
  let asked: string | null = null;
  /** The number of the last request: an answer to an earlier one is dropped. */
  let ticket = 0;
  const sync = () => {
    const open = app.store.getState().subd;
    if (open?.previewing === true) {
      return;
    }
    const soft = showsHandle(open) && open.selection.size > 0 ? softSelectionOf(ui.getState().handleSettings) : null;
    if (open === null || soft === null) {
      if (asked !== null) {
        asked = null;
        ticket += 1;
        changed(null);
      }
      return;
    }
    const text = JSON.stringify(soft);
    if (text === asked && open.selection === selection && open.held.cage === cage) {
      return;
    }
    asked = text;
    selection = open.selection;
    cage = open.held.cage;
    ticket += 1;
    const mine = ticket;
    void app.actions.subdInfluence([...open.selection.values()], soft).then((influence) => {
      if (mine === ticket) {
        changed(influence);
      }
    });
  };
  const stops = [app.store.subscribe(sync), ui.subscribe(sync)];
  sync();
  return () => {
    ticket += 1;
    stops.forEach((stop) => stop());
  };
}
