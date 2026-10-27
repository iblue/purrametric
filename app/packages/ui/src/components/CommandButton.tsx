// A command as a button: its icon, label and tooltip with the shortcut, disabled when the command is, pressed when
// it is active.
import { type CommandContext, shortcutText } from '../commands/command';
import { commandById } from '../commands/registry';
import { Icon } from '../icons';

/** The looks of command buttons in the different bars. */
export type CommandButtonStyle = 'manager' | 'title' | 'hud';

/** Properties of a command button. */
export interface CommandButtonProps {
  readonly id: string;
  readonly context: CommandContext;
  readonly look: CommandButtonStyle;
}

const CLASS: Readonly<Record<CommandButtonStyle, string>> = { manager: 'cm-btn', title: 'tb-btn', hud: 'hud-btn' };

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
      className={`${CLASS[look]}${command.active(context) ? ' active' : ''}`}
      data-command={id}
      disabled={!command.enabled(context)}
      title={title}
      aria-label={label}
      aria-pressed={command.active(context)}
      onClick={() => command.run(context)}
    >
      <Icon name={command.icon} />
      {look === 'manager' && <span>{label}</span>}
    </button>
  );
}
