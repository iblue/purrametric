// The frame of the surface at the selection, which the manipulator stands in while its space is Selection or Normal. The
// kernel is the one that knows it (the centre of the limit points of the selected vertices, the mean normal of the
// surface there, the first selected edge); this asks for it when the selection or the cage changes and keeps the answer
// for the manipulator.
import type { FrameView, Revived } from '@purrametric/protocol';
import { type App, type SubdSelection } from '@purrametric/store';

/** What the manipulator needs of the frame of a selection. */
export interface SelectionFrame {
  /** The frame for the current selection, or none while the kernel has not answered for it. */
  current(selection: SubdSelection): Revived<FrameView> | null;
  /** Stops following the store. */
  dispose(): void;
}

/** The selection as a text that tells different selections apart: the keys of its elements in the order selected. */
function selectionKey(selection: SubdSelection): string {
  return [...selection.keys()].join(',');
}

/**
 * Follows the open cage and asks the kernel for the frame of the selection whenever it can have changed: the selection is
 * another, or the cage is (after an edit, not during a preview, which the manipulator does not follow). While `wanted`
 * says no (the space is World or View) nothing is asked.
 *
 * The frame of an earlier cage stays shown until the answer for the new one comes, so that the manipulator does not
 * flicker after an edit; the frame of another selection is never shown.
 *
 * # Parameters
 * - `wanted`: whether the manipulator is in a space that stands in the frame of the selection now.
 * - `changed`: called when a frame arrives, so that the view is drawn again.
 *
 * # Cost
 * One request per change of the selection or of the cage, when wanted.
 */
export function followSelectionFrame(app: App, wanted: () => boolean, changed: () => void): SelectionFrame {
  let shown: { readonly key: string; readonly frame: Revived<FrameView> } | null = null;
  let askedKey: string | null = null;
  let askedCage: object | null = null;
  /** The number of the last request: an answer to an earlier one is dropped. */
  let ticket = 0;
  const sync = () => {
    const open = app.store.getState().subd;
    if (open === null || open.selection.size === 0 || open.previewing || !wanted()) {
      return;
    }
    const key = selectionKey(open.selection);
    if (key === askedKey && open.held.cage === askedCage) {
      return;
    }
    askedKey = key;
    askedCage = open.held.cage;
    ticket += 1;
    const mine = ticket;
    void app.actions.subdFrame([...open.selection.values()]).then((frame) => {
      if (mine === ticket && frame !== null) {
        shown = { key, frame };
        changed();
      }
    });
  };
  const stop = app.store.subscribe(sync);
  sync();
  return {
    current: (selection) => (shown !== null && shown.key === selectionKey(selection) ? shown.frame : null),
    dispose: stop,
  };
}
