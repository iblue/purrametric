// The edits of the open sketch that the controls of the pages make: a value typed, a text changed, a relation removed.
import type { App, Op } from '@purrametric/store';
import type { StoreApi } from 'zustand/vanilla';

import { inTurn } from '../../sketch-turn';
import type { UiState } from '../../ui-store';

/**
 * Applies a batch of operations to the open sketch as one step of its history, in its turn after what the user drew before
 * (see `inTurn`); nothing if the sketch closed meanwhile.
 */
export function editInTurn(app: App, ui: StoreApi<UiState>, ops: readonly Op[]): void {
  inTurn(ui, () => {
    if (app.store.getState().sketch !== null) {
      void app.actions.editSketch(ops);
    }
  });
}
