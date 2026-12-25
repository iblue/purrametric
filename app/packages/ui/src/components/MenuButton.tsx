// A button that opens a menu of commands under it: its name with an arrow, and while it is open the menu with the
// backdrop that closes it when the user presses beside it. The menus of the panels of the command toolbar and those of
// the title bar are such buttons.
import { useLayoutEffect, useRef, useState } from 'react';

import { commandById } from '../commands/registry';
import { CommandMenu, type MenuLayout } from './CommandMenu';
import { MENU_MARGIN, placedWithin } from './menu-place';
import { useCommandContext } from './use-commands';
import { useWindowResize } from './use-window-resize';

/** Properties of a button that opens a menu. */
export interface MenuButtonProps {
  /** The class of the button, for its look. */
  readonly className: string;
  /** The name the button shows, which also names its menu for screen readers. */
  readonly label: string;
  /** The name of the button for screen readers, where it says more than `label`; `label` if none. */
  readonly buttonLabel?: string;
  /** The ids of the commands of the menu, in sections. */
  readonly sections: readonly (readonly string[])[];
  readonly layout: MenuLayout;
  /** Called with the command the user chose, before the command runs. */
  readonly onChosen?: (id: string) => void;
}

/** Properties of an open menu. */
interface OpenMenuProps extends Pick<MenuButtonProps, 'label' | 'sections' | 'layout'> {
  /** Called with the command the user chose, before the command runs, if anything is to be. */
  readonly onChosen: ((id: string) => void) | undefined;
  /** Where the button is on the page: the menu opens under it, as far left as the window lets it. */
  readonly anchor: DOMRect;
  /** Closes the menu, and gives the focus back to the button if `refocus`. */
  readonly onClose: (refocus: boolean) => void;
}

/**
 * The open menu, with the backdrop that closes it when the user presses beside it. It renders again on every change of
 * the state while it is open, so that what is enabled stays current.
 */
function OpenMenu({ label, sections, layout, onChosen, anchor, onClose }: OpenMenuProps) {
  const context = useCommandContext();
  const place = useRef<HTMLDivElement>(null);
  const [left, setLeft] = useState(anchor.left);
  useLayoutEffect(() => {
    const width = place.current?.offsetWidth ?? 0;
    setLeft(placedWithin(anchor.left, width, window.innerWidth));
  }, [anchor]);
  return (
    <div className="ctx-back" onPointerDown={() => onClose(false)}>
      <div
        ref={place}
        className="ctx-place"
        style={{ left, top: anchor.bottom, maxHeight: `calc(100vh - ${anchor.bottom + MENU_MARGIN}px)` }}
      >
        <CommandMenu
          sections={sections}
          context={context}
          layout={layout}
          label={label}
          onChoose={(id) => {
            onChosen?.(id);
            const command = commandById(id);
            // The focus returns first: a command that moves it on (a page that takes a field) does so after. One that
            // takes the keys leaves it to the page, where they reach the view.
            onClose(!command.takesKeys);
            command.run(context);
          }}
          onClose={() => onClose(true)}
        />
      </div>
    </div>
  );
}

/**
 * A button that opens a menu of commands under it, where the button stands while the menu is open: a window that
 * changes its size takes both along. It renders again when its properties change, not on other changes
 * of the state while its menu is closed.
 */
export function MenuButton({ className, label, buttonLabel, sections, layout, onChosen }: MenuButtonProps) {
  const button = useRef<HTMLButtonElement>(null);
  const [anchor, setAnchor] = useState<DOMRect | null>(null);
  const placeUnderButton = () => setAnchor(button.current?.getBoundingClientRect() ?? null);
  useWindowResize(() => {
    if (anchor !== null) {
      placeUnderButton();
    }
  });
  return (
    <>
      <button
        ref={button}
        className={className}
        aria-haspopup="menu"
        aria-expanded={anchor !== null}
        aria-label={buttonLabel ?? label}
        data-commands={sections.flat().join(' ')}
        onClick={placeUnderButton}
      >
        <span className="menu-name">{label}</span>
        <span className="menu-arrow" aria-hidden="true" />
      </button>
      {anchor !== null && (
        <OpenMenu
          label={label}
          sections={sections}
          layout={layout}
          onChosen={onChosen}
          anchor={anchor}
          onClose={(refocus) => {
            setAnchor(null);
            if (refocus) {
              button.current?.focus();
            }
          }}
        />
      )}
    </>
  );
}
