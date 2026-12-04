// The view selector in the 3D view. While the UI's state holds one, the viewer shows it around the model and its
// controller takes the pointer and the keys of the view from the mode; a tag at the pointer names the view of the face
// under it. It is put away by choosing a face, by Escape or the command that showed it, and by turning to anything
// else: a press outside of the view, or its context menu.
import type { Viewer } from '@purrametric/viewer/api';
import { type RefObject, useEffect, useRef } from 'react';

import { useTranslate, useUi, useUiContext } from '../context';
import type { ModeController, PointerInput } from '../modes/controller';
import { type ViewSelectorController, viewSelectorController } from '../modes/view-selector';
import { POINTER_CARD_OFFSET } from './DebugHoverCard';

/** The elements a press on which leaves the selector alone: its own command, which puts it away itself. */
const OWN_COMMAND = '[data-command="viewSelector"]';

/**
 * Shows the view selector in the viewer while the UI's state holds one, and gives its controller while it is shown,
 * none otherwise. When the selector appears, the pointer passes to it where it rests: what the mode showed under it
 * (its hover) is taken back, and the selector's face under it is found without the pointer having to move first.
 *
 * # Preconditions
 * `overlay` is the canvas the pointer events of `viewer` come from; `mode` holds the controller of the mode and
 * `pointer` where the pointer was last seen on the view, none while it is elsewhere.
 */
export function useViewSelector(
  viewer: Viewer | null,
  overlay: HTMLCanvasElement | null,
  mode: RefObject<ModeController | null>,
  pointer: RefObject<PointerInput | null>,
): RefObject<ViewSelectorController | null> {
  const { app, ui, environment } = useUiContext();
  const shown = useUi((state) => state.viewSelector !== null);
  const controller = useRef<ViewSelectorController | null>(null);
  useEffect(() => {
    if (!shown || viewer === null || overlay === null) {
      return;
    }
    mode.current?.pointerLeave();
    const created = viewSelectorController({ app, ui, viewer, environment });
    controller.current = created;
    if (pointer.current !== null) {
      created.pointerMove(pointer.current);
    }
    const close = () => ui.setState({ viewSelector: null });
    const pressed = (event: PointerEvent) => {
      if (event.target instanceof Element && event.target !== overlay && event.target.closest(OWN_COMMAND) === null) {
        close();
      }
    };
    // Alt alone would move the focus to the browser's menu; here it reaches the faces at the back.
    const alt = (event: KeyboardEvent) => {
      if (event.key === 'Alt') {
        event.preventDefault();
        created.reachBehind(event.type === 'keydown');
      }
    };
    // In the capture phase, so that the selector is away before what was pressed acts.
    window.addEventListener('pointerdown', pressed, true);
    window.addEventListener('keydown', alt);
    window.addEventListener('keyup', alt);
    const unsubscribe = ui.subscribe((state) => {
      if (state.menu !== null && state.viewSelector !== null) {
        close();
      }
    });
    return () => {
      unsubscribe();
      window.removeEventListener('pointerdown', pressed, true);
      window.removeEventListener('keydown', alt);
      window.removeEventListener('keyup', alt);
      controller.current = null;
      created.dispose();
    };
  }, [shown, viewer, overlay, mode, pointer, app, ui, environment]);
  return controller;
}

/** The tag at the pointer that names the view of the selector's face under it. */
export function ViewSelectorTag() {
  const t = useTranslate();
  const hover = useUi((state) => state.viewSelector?.hover ?? null);
  if (hover === null) {
    return null;
  }
  return (
    <div
      className="view-selector-tag"
      role="tooltip"
      style={{ left: hover.at.x + POINTER_CARD_OFFSET, top: hover.at.y + POINTER_CARD_OFFSET }}
    >
      {t(`view.${hover.view}`)}
    </div>
  );
}
