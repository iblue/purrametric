// The controller of the view selector. While the 3D view shows the selector, the pointer belongs to it instead of the
// mode: the face under the pointer is highlighted and named, a click on a face turns the view to the face's standard
// view, a click beside the faces or Escape puts the selector away. Alt reaches the faces a nearer face covers. The
// selector is the viewer's: it draws it and says which face lies under a position; this decides what a press means.
import type { ScreenPoint, StandardView } from '@purrametric/viewer/api';

import { type ControllerDependencies, type ModeController, PRIMARY_BUTTON } from './controller';

/** The controller of the view selector: that of a mode, which can also be told that Alt was pressed or released. */
export interface ViewSelectorController extends ModeController {
  /**
   * Says whether the pointer now reaches behind the nearest face (Alt pressed or released while it rests): the face
   * under it is found again.
   */
  reachBehind(behind: boolean): void;
}

/**
 * Shows the view selector in the viewer and gives the controller of it; disposing the controller removes the selector
 * again. Choosing a view and closing both end in `viewSelector: null` of the UI's state, on which whoever created the
 * controller disposes it.
 *
 * # Preconditions
 * The viewer shows no selector, and the UI's state says that one is shown.
 */
export function viewSelectorController({ ui, viewer }: ControllerDependencies): ViewSelectorController {
  /** Where the pointer was last seen on the view, or none while it is elsewhere. */
  let pointer: ScreenPoint | null = null;
  /** Names the view of the face under the pointer in the tag at the pointer, or takes the tag away. */
  const name = (view: StandardView | null) => {
    ui.setState({ viewSelector: { hover: view === null || pointer === null ? null : { view, at: pointer } } });
  };
  // The viewer tells when the camera moved another face under the resting pointer.
  const shown = viewer.showViewSelector(name);
  const close = () => ui.setState({ viewSelector: null });
  const point = (at: ScreenPoint | null, behind: boolean) => {
    pointer = at;
    name(shown.point(at, behind));
  };
  return {
    pickable: () => [],
    pointerDown(input) {
      if (input.button !== PRIMARY_BUTTON) {
        return;
      }
      const view = shown.viewAt(input.screen, input.behind);
      if (view !== null) {
        viewer.showStandardView(view);
      }
      close();
    },
    pointerMove: (input) => point(input.screen, input.behind),
    pointerUp() {},
    doubleClick() {},
    pointerLeave: () => point(null, false),
    reachBehind(behind) {
      if (pointer !== null) {
        point(pointer, behind);
      }
    },
    wheel: () => false,
    keyDown({ key }) {
      if (key !== 'Escape') {
        return false;
      }
      close();
      return true;
    },
    paint() {},
    dispose: () => shown.close(),
  };
}
