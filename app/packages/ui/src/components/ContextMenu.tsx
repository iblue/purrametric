// The context menu: commands at the pointer in groups, disabled where they do not apply. A click outside closes it. It
// opens down and to the right of the pointer, moved up and to the left as far as it must be to lie inside the window;
// one taller than the window scrolls.
import type { ScreenPoint } from '@purrametric/viewer/api';
import { useCallback, useLayoutEffect, useRef, useState } from 'react';

import { sectioned } from '../commands/command';
import { commandById } from '../commands/registry';
import { useUi, useUiContext } from '../context';
import type { ContextMenu as ContextMenuState } from '../ui-store';
import { CommandMenu } from './CommandMenu';
import { MENU_MARGIN, placedWithin } from './menu-place';
import { useCommandContext } from './use-commands';
import { useWindowResize } from './use-window-resize';

/** The top left corner of the window, where a menu is measured before it is placed. */
const CORNER: ScreenPoint = { x: 0, y: 0 };

/** The open context menu, if any; while none is open it renders again only when one opens. */
export function ContextMenu() {
  const menu = useUi((state) => state.menu);
  return menu === null ? null : <OpenContextMenu menu={menu} />;
}

/**
 * The open context menu. It renders again on every change of the state, so that what is enabled stays current.
 */
function OpenContextMenu({ menu }: { readonly menu: ContextMenuState }) {
  const context = useCommandContext();
  const { ui } = useUiContext();
  const close = () => ui.setState({ menu: null });
  const place = useRef<HTMLDivElement>(null);
  // Where the menu stands for the place it opens at. Before it is placed it stands in the corner of the window, where
  // it has the whole width of the window and so its own size, measured before it is painted.
  const [placed, setPlaced] = useState<{ readonly opens: ScreenPoint; readonly at: ScreenPoint } | null>(null);
  const at = placed !== null && placed.opens === menu.at ? placed.at : CORNER;
  const placeInWindow = useCallback(() => {
    const size = place.current?.getBoundingClientRect();
    setPlaced({
      opens: menu.at,
      at: {
        x: placedWithin(menu.at.x, size?.width ?? 0, window.innerWidth),
        y: placedWithin(menu.at.y, size?.height ?? 0, window.innerHeight),
      },
    });
  }, [menu.at]);
  useLayoutEffect(placeInWindow, [placeInWindow]);
  useWindowResize(placeInWindow);
  return (
    <div className="ctx-back" onPointerDown={close} onContextMenu={(event) => event.preventDefault()}>
      <div
        ref={place}
        className="ctx-place"
        style={{ left: at.x, top: at.y, maxHeight: `calc(100vh - ${2 * MENU_MARGIN}px)` }}
      >
        <CommandMenu
          sections={sectioned(menu.commands)}
          context={context}
          layout="list"
          label={context.t('menu.commands')}
          onChoose={(id) => {
            close();
            commandById(id).run(context);
          }}
          onClose={close}
        />
      </div>
    </div>
  );
}
