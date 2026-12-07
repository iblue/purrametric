// The history a mode edits in place of the part's: the open sketch and the open cage each have steps of their own, which the
// commands Undo and Redo walk while the mode is open. A mode that has none (the model, a feature's page) does not appear.
import type { App, AppState, Mode } from '@purrametric/store';

/** The history of a mode: whether there is a step to go back or forward to, and going. */
export interface ModeHistory {
  canUndo(state: AppState): boolean;
  canRedo(state: AppState): boolean;
  undo(app: App): Promise<void>;
  redo(app: App): Promise<void>;
}

/** The histories of the modes that have one of their own. */
export const MODE_HISTORY: Readonly<Partial<Record<Mode['kind'], ModeHistory>>> = {
  sketch: {
    canUndo: (state) => state.sketch?.canUndo ?? false,
    canRedo: (state) => state.sketch?.canRedo ?? false,
    undo: (app) => app.actions.undoSketch(),
    redo: (app) => app.actions.redoSketch(),
  },
  subd: {
    canUndo: (state) => state.subd?.canUndo ?? false,
    canRedo: (state) => state.subd?.canRedo ?? false,
    undo: (app) => app.actions.undoSubd(),
    redo: (app) => app.actions.redoSubd(),
  },
};
