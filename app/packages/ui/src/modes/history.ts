// The history a mode edits in place of the part's: the open sketch, the open cage and the open page of a feature each have
// steps of their own, which the commands Undo and Redo walk while the mode is open. A mode that has none (the model) does
// not appear.
import type { App, AppState, Mode } from '@purrametric/store';

import type { UiState } from '../ui-store';

/** The history of a mode: whether there is a step to go back or forward to, and going. */
export interface ModeHistory {
  canUndo(state: AppState, uiState: UiState): boolean;
  canRedo(state: AppState): boolean;
  undo(app: App, uiState: UiState): void;
  redo(app: App): void;
}

/** The histories of the modes that have one of their own. */
export const MODE_HISTORY: Readonly<Partial<Record<Mode['kind'], ModeHistory>>> = {
  sketch: {
    // The clicks a tool holds are the last things the user did: they go before the steps of the sketch.
    canUndo: (state, { sketchBack }) => sketchBack !== null || (state.sketch?.canUndo ?? false),
    canRedo: (state) => state.sketch?.canRedo ?? false,
    undo(app, { sketchBack }) {
      if (sketchBack) {
        sketchBack();
      } else {
        void app.actions.undoSketch();
      }
    },
    redo: (app) => void app.actions.redoSketch(),
  },
  subd: {
    canUndo: (state) => state.subd?.canUndo ?? false,
    canRedo: (state) => state.subd?.canRedo ?? false,
    undo: (app) => void app.actions.undoSubd(),
    redo: (app) => void app.actions.redoSubd(),
  },
  editFeature: {
    canUndo: (state) => state.draftHistory.past.length > 0,
    canRedo: (state) => state.draftHistory.future.length > 0,
    undo: (app) => app.actions.undoDraft(),
    redo: (app) => app.actions.redoDraft(),
  },
};
