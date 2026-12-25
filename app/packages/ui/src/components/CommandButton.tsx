// A command as a button: its icon, label and tooltip with the shortcut, disabled when the command is, pressed when
// it is active. The bars, the corner of the view and the segments of a panel show the icon alone; the command toolbar
// and the menus show the label beside it.
import { memo } from 'react';

import { ariaKeyShortcuts, shortcutText } from '../commands/command';
import { commandById } from '../commands/registry';
import { useTranslate } from '../context';
import { Icon } from '../icons';
import { useCommandValue, useCurrentCommandContext } from './use-commands';

/**
 * The looks of command buttons: in the command toolbar, as a segment of a panel of the command toolbar, as the button
 * that opens the search of commands, in the title bar, the HUD of the view, a menu of the HUD, the corner of the view,
 * and a banner over the view.
 */
export type CommandButtonStyle = 'manager' | 'segment' | 'search' | 'title' | 'hud' | 'menu' | 'corner' | 'banner';

/** Properties of a command button. */
export interface CommandButtonProps {
  readonly id: string;
  readonly look: CommandButtonStyle;
}

/** What a button shows of the state: whether its command is enabled and whether it is active. */
interface Flags {
  readonly enabled: boolean;
  readonly active: boolean;
}

/** Whether two buttons' flags are the same. */
function sameFlags(a: Flags, b: Flags): boolean {
  return a.enabled === b.enabled && a.active === b.active;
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
  banner: { className: 'banner-btn', labelled: true },
};

/**
 * The button of a command. It renders again when its command becomes enabled or disabled, active or not, or the
 * language changes, not on other changes of the state; a click runs the command on the state of the click, and gives up
 * the focus for one that takes the keys.
 */
export const CommandButton = memo(function CommandButton({ id, look }: CommandButtonProps) {
  const command = commandById(id);
  const t = useTranslate();
  const current = useCurrentCommandContext();
  const { enabled, active } = useCommandValue(
    (context) => ({ enabled: command.enabled(context), active: command.active(context) }),
    sameFlags,
  );
  const label = t(command.label);
  const tip = t(command.tip);
  const title = command.shortcut
    ? t('command.tooltipWithShortcut', { label, shortcut: shortcutText(command.shortcut, t), tip })
    : t('command.tooltip', { label, tip });
  return (
    <button
      className={`${LOOKS[look].className}${active ? ' active' : ''}`}
      data-command={id}
      disabled={!enabled}
      title={title}
      aria-label={label}
      aria-keyshortcuts={command.shortcut ? ariaKeyShortcuts(command.shortcut) : undefined}
      aria-pressed={active}
      onClick={(event) => {
        if (command.takesKeys) {
          event.currentTarget.blur();
        }
        command.run(current());
      }}
    >
      <Icon name={command.icon} />
      {LOOKS[look].labelled && <span>{label}</span>}
      {LOOKS[look].hinted && command.shortcut && <kbd className="cm-key">{shortcutText(command.shortcut, t)}</kbd>}
    </button>
  );
});
