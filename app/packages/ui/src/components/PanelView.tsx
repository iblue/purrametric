// A panel of the command toolbar: its promoted commands as buttons (or as one segmented control), and under them its
// name with an arrow, which opens the menu of every command of the panel. A command run from the menu becomes the first
// button of the panel (see `shownCommands`).
import type { CommandPanel } from '../commands/panel';
import { shownCommands } from '../commands/panel';
import { recentCommand, withRecentCommand } from '../commands/recent-commands';
import { useTranslate, useUi, useUiContext } from '../context';
import type { CommandTab } from '../ui-store';
import { CommandButton } from './CommandButton';
import { MenuButton } from './MenuButton';

/** Properties of a panel. */
export interface PanelViewProps {
  readonly entry: CommandPanel;
  /** The tab the panel is on, under which its last used command is kept. */
  readonly tab: CommandTab;
}

/** A panel. It renders again when its shown commands or the language change, not on other changes of the state. */
export function PanelView({ entry, tab }: PanelViewProps) {
  const t = useTranslate();
  const { ui } = useUiContext();
  const recent = useUi((state) => recentCommand(state.recentCommands, tab, entry.id));
  const label = t(entry.label);
  const segmented = entry.look === 'segmented';
  return (
    <div className="cm-panel" role="group" aria-label={label}>
      <div className={segmented ? 'cm-segments' : 'cm-buttons'}>
        {shownCommands(entry, recent).map((id) => (
          <CommandButton key={id} id={id} look={segmented ? 'segment' : 'manager'} />
        ))}
      </div>
      <MenuButton
        className="cm-panel-label"
        label={label}
        buttonLabel={t('panel.menu', { panel: label })}
        sections={entry.sections}
        layout="columns"
        onChosen={(id) => {
          if (entry.look === 'buttons') {
            ui.setState({ recentCommands: withRecentCommand(ui.getState().recentCommands, tab, entry.id, id) });
          }
        }}
      />
    </div>
  );
}
