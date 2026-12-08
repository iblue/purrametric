// A command as a button: its icon, label and tooltip with the shortcut, disabled when the command is, pressed when
// it is active. The bars, the corner of the view and the segments of a panel show the icon alone; the command toolbar
// and the menus show the label beside it.
import { ariaKeyShortcuts, type CommandContext, shortcutText } from '../commands/command';
import { commandById } from '../commands/registry';
import { Icon } from '../icons';

/**
 * The looks of command buttons: in the command toolbar, as a segment of a panel of the command toolbar, as the button
 * that opens the search of commands, in the title bar, the HUD of the view, a menu of the HUD, and the corner of the
 * view.
 */
export type CommandButtonStyle = 'manager' | 'segment' | 'search' | 'title' | 'hud' | 'menu' | 'corner';

/** Properties of a command button. */
export interface CommandButtonProps {
  readonly id: string;
  readonly context: CommandContext;
  readonly look: CommandButtonStyle;
}

/** The class of each look, whether it shows the label beside the icon, and whether it also shows its shortcut. */
const LOOKS: Readonly<
  Record<CommandButtonStyle, { readonly className: string; readonly labelled: boolean; readonly hinted?: boolean }>
> = {
  manager: { className: 'cm-btn', labelled: true },
  segment: { className: 'cm-seg', labelled: false },
  search: { className: 'cm-search-open', labelled: true, hinted: true },
  title: { className: 'tb-btn', labelled: false },
  hud: { className: 'hud-btn', labelled: false },
  menu: { className: 'hud-item', labelled: true },
  corner: { className: 'cc-btn', labelled: false },
};

/** The button of a command. */
export function CommandButton({ id, context, look }: CommandButtonProps) {
  const command = commandById(id);
  const { t } = context;
  const label = t(command.label);
  const tip = t(command.tip);
  const title = command.shortcut
    ? t('command.tooltipWithShortcut', { label, shortcut: shortcutText(command.shortcut, t), tip })
    : t('command.tooltip', { label, tip });
  return (
    <button
      className={`${LOOKS[look].className}${command.active(context) ? ' active' : ''}`}
      data-command={id}
      disabled={!command.enabled(context)}
      title={title}
      aria-label={label}
      aria-keyshortcuts={command.shortcut ? ariaKeyShortcuts(command.shortcut) : undefined}
      aria-pressed={command.active(context)}
      onClick={() => command.run(context)}
    >
      <Icon name={command.icon} />
      {LOOKS[look].labelled && <span>{label}</span>}
      {LOOKS[look].hinted && command.shortcut && <kbd className="cm-key">{shortcutText(command.shortcut, t)}</kbd>}
    </button>
  );
}
