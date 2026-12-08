// A menu of commands in sections: each with its icon, name and shortcut, greyed where the command is disabled. The
// sections stand one below the other, or side by side as columns. The menu takes the focus when it opens and the keys
// while it is open: the arrow keys move through the enabled items, Enter and Space run the one in focus, Escape
// (wherever the focus is) and Tab close it.
import { type KeyboardEvent, useEffect, useLayoutEffect, useRef } from 'react';

import { ariaKeyShortcuts, type CommandContext, ENTER_KEY, SPACE_KEY, shortcutText } from '../commands/command';
import { isMenuKey, type MenuPosition, moveInMenu } from '../commands/menu-navigation';
import { commandById } from '../commands/registry';
import { Icon } from '../icons';

/** How a menu lays its sections out: stacked with a line between them, or as columns. */
export type MenuLayout = 'list' | 'columns';

/** Properties of a menu of commands. */
export interface CommandMenuProps {
  /** The ids of the commands, in sections. */
  readonly sections: readonly (readonly string[])[];
  readonly context: CommandContext;
  readonly layout: MenuLayout;
  /** The name of the menu for screen readers. */
  readonly label: string;
  /** Called with the command the user chose; only an enabled command can be chosen. */
  readonly onChoose: (id: string) => void;
  /** Called when the user closes the menu by a key. */
  readonly onClose: () => void;
}

/** The item at a position, or none. */
function itemAt(menu: HTMLElement, position: MenuPosition): HTMLElement | null {
  return menu.querySelector<HTMLElement>(`[data-section="${position.section}"][data-item="${position.item}"]`);
}

/** The position of the item in focus, or none if the focus is not on an item of the menu. */
function focusedPosition(menu: HTMLElement): MenuPosition | null {
  const focused = document.activeElement;
  if (!(focused instanceof HTMLElement) || !menu.contains(focused)) {
    return null;
  }
  const { section, item } = focused.dataset;
  return section === undefined || item === undefined ? null : { section: Number(section), item: Number(item) };
}

/** A menu of commands. */
export function CommandMenu({ sections, context, layout, label, onChoose, onClose }: CommandMenuProps) {
  const menu = useRef<HTMLDivElement>(null);
  const focused = useRef(false);
  const shape = sections.map((section) => section.map((id) => commandById(id).enabled(context)));
  useLayoutEffect(() => {
    // The first enabled item takes the focus as the menu opens, so that the keys reach it (the menu itself if no item
    // is enabled, so that Escape still closes it); a change of what is enabled while it is open leaves the focus where
    // it is. Before the menu is painted, so that no key pressed once it shows reaches the button that opened it.
    if (focused.current || menu.current === null) {
      return;
    }
    focused.current = true;
    const first = moveInMenu(shape, null, 'Home');
    (first ? itemAt(menu.current, first) : menu.current)?.focus();
  }, [shape]);
  useEffect(() => {
    // In the capture phase, so that Escape closes the menu wherever the focus is, before anything else sees it.
    const escaped = (event: globalThis.KeyboardEvent) => {
      if (event.key === 'Escape') {
        event.preventDefault();
        event.stopPropagation();
        onClose();
      }
    };
    window.addEventListener('keydown', escaped, true);
    return () => window.removeEventListener('keydown', escaped, true);
  }, [onClose]);
  const keyed = (event: KeyboardEvent<HTMLDivElement>) => {
    const open = menu.current;
    if (open === null) {
      return;
    }
    // The keys belong to the menu while it is open, none reaches the shortcuts of the commands.
    event.stopPropagation();
    if (isMenuKey(event.key)) {
      event.preventDefault();
      const target = moveInMenu(shape, focusedPosition(open), event.key);
      if (target) {
        itemAt(open, target)?.focus();
      }
    } else if (event.key === 'Tab') {
      event.preventDefault();
      onClose();
    } else if (event.key === ENTER_KEY || event.key === SPACE_KEY) {
      event.preventDefault();
      const at = focusedPosition(open);
      const id = at === null ? undefined : sections[at.section]?.[at.item];
      if (at !== null && id !== undefined && shape[at.section]?.[at.item] === true) {
        onChoose(id);
      }
    }
  };
  return (
    <div
      ref={menu}
      className={`ctx-menu ctx-${layout}`}
      role="menu"
      tabIndex={-1}
      aria-label={label}
      onKeyDown={keyed}
      onPointerDown={(event) => event.stopPropagation()}
    >
      {sections.map((section, s) => (
        // oxlint-disable-next-line react/no-array-index-key
        <div key={s} className="ctx-section" role="group">
          {section.map((id, i) => {
            const command = commandById(id);
            const enabled = shape[s]?.[i] === true;
            return (
              <div
                key={id}
                role="menuitem"
                tabIndex={-1}
                aria-label={context.t(command.label)}
                data-command={id}
                data-section={s}
                data-item={i}
                aria-disabled={!enabled}
                aria-current={command.active(context) ? true : undefined}
                aria-keyshortcuts={command.shortcut ? ariaKeyShortcuts(command.shortcut) : undefined}
                title={context.t(command.tip)}
                className={`ctx-item${enabled ? '' : ' disabled'}${command.active(context) ? ' active' : ''}`}
                onClick={() => enabled && onChoose(id)}
              >
                <span className="ctx-icon">
                  <Icon name={command.icon} />
                </span>
                {context.t(command.label)}
                {command.shortcut && (
                  <span className="ctx-short" aria-hidden="true">
                    {shortcutText(command.shortcut, context.t)}
                  </span>
                )}
              </div>
            );
          })}
        </div>
      ))}
    </div>
  );
}
