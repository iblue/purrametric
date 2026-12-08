// A panel of the command toolbar: its promoted commands as buttons (or as one segmented control), and under them its
// name with an arrow, which opens the menu of every command of the panel. A command run from the menu becomes the first
// button of the panel (see `shownCommands`).
import { useLayoutEffect, useRef, useState } from 'react';

import type { CommandContext } from '../commands/command';
import type { CommandPanel } from '../commands/panel';
import { shownCommands } from '../commands/panel';
import { recentCommand, withRecentCommand } from '../commands/recent-commands';
import { commandById } from '../commands/registry';
import type { CommandTab } from '../ui-store';
import { CommandButton } from './CommandButton';
import { CommandMenu } from './CommandMenu';

/** The space kept between a menu and the edge of the window, in CSS pixels. */
export const MENU_MARGIN = 8;

/** Properties of a panel. */
export interface PanelViewProps {
  readonly entry: CommandPanel;
  /** The tab the panel is on, under which its last used command is kept. */
  readonly tab: CommandTab;
  readonly context: CommandContext;
}

/** Properties of the menu of a panel. */
interface PanelMenuProps extends PanelViewProps {
  /** Where the name of the panel is on the page: the menu opens under it, as far left as the window lets it. */
  readonly anchor: DOMRect;
  /** Closes the menu, and gives the focus back to the name of the panel if `refocus`. */
  readonly onClose: (refocus: boolean) => void;
}

/** The open menu of a panel, with the backdrop that closes it when the user presses beside it. */
function PanelMenu({ entry, tab, context, anchor, onClose }: PanelMenuProps) {
  const place = useRef<HTMLDivElement>(null);
  const [left, setLeft] = useState(anchor.left);
  useLayoutEffect(() => {
    const width = place.current?.offsetWidth ?? 0;
    setLeft(Math.max(MENU_MARGIN, Math.min(anchor.left, window.innerWidth - width - MENU_MARGIN)));
  }, [anchor]);
  const { ui, t } = context;
  return (
    <div className="ctx-back" onPointerDown={() => onClose(false)}>
      <div
        ref={place}
        className="ctx-place"
        style={{ left, top: anchor.bottom, maxHeight: `calc(100vh - ${anchor.bottom + MENU_MARGIN}px)` }}
      >
        <CommandMenu
          sections={entry.sections}
          context={context}
          layout="columns"
          label={t(entry.label)}
          onChoose={(id) => {
            if (entry.look === 'buttons') {
              ui.setState({ recentCommands: withRecentCommand(ui.getState().recentCommands, tab, entry.id, id) });
            }
            // The focus returns first: a command that moves it on (a page that takes a field) does so after.
            onClose(true);
            commandById(id).run(context);
          }}
          onClose={() => onClose(true)}
        />
      </div>
    </div>
  );
}

/** A panel. */
export function PanelView({ entry, tab, context }: PanelViewProps) {
  const { t, uiState } = context;
  const name = useRef<HTMLButtonElement>(null);
  const [anchor, setAnchor] = useState<DOMRect | null>(null);
  const label = t(entry.label);
  const segmented = entry.look === 'segmented';
  return (
    <div className="cm-panel" role="group" aria-label={label}>
      <div className={segmented ? 'cm-segments' : 'cm-buttons'}>
        {shownCommands(entry, recentCommand(uiState.recentCommands, tab, entry.id)).map((id) => (
          <CommandButton key={id} id={id} context={context} look={segmented ? 'segment' : 'manager'} />
        ))}
      </div>
      <button
        ref={name}
        className="cm-panel-label"
        aria-haspopup="menu"
        aria-expanded={anchor !== null}
        aria-label={t('panel.menu', { panel: label })}
        data-commands={entry.sections.flat().join(' ')}
        onClick={() => setAnchor(name.current?.getBoundingClientRect() ?? null)}
      >
        <span className="cm-panel-name">{label}</span>
        <span className="cm-arrow" aria-hidden="true" />
      </button>
      {anchor !== null && (
        <PanelMenu
          entry={entry}
          tab={tab}
          context={context}
          anchor={anchor}
          onClose={(refocus) => {
            setAnchor(null);
            if (refocus) {
              name.current?.focus();
            }
          }}
        />
      )}
    </div>
  );
}
