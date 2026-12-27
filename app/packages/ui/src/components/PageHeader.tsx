// The head of a page of the feature settings: its icon and title with the buttons that confirm and cancel it, and the
// box that shows why a page's answer from the kernel failed.
import type { CommandContext } from '../commands/command';
import { commandById } from '../commands/registry';
import type { Message } from '../i18n/i18n';
import { Icon, type IconName } from '../icons';
import { MessageText } from './MessageText';

/** What a button of the head does. */
export interface PageAction {
  readonly enabled: boolean;
  readonly run: () => void;
  readonly label: string;
  readonly icon: IconName;
}

/**
 * The action of a command in `context`, for a button that shows it outside the command toolbar.
 *
 * # Preconditions
 * `id` is the id of a command of the registry.
 */
export function commandAction(context: CommandContext, id: string): PageAction {
  const command = commandById(id);
  return {
    enabled: command.enabled(context),
    run: () => command.run(context),
    label: context.t(command.label),
    icon: command.icon,
  };
}

/** Properties of the head of a page. */
export interface PageHeaderProps {
  readonly icon: IconName;
  readonly title: string;
  readonly ok: PageAction;
  readonly cancel: PageAction;
}

/** The head of a page: icon, title, OK and Cancel. */
export function PageHeader({ icon, title, ok, cancel }: PageHeaderProps) {
  return (
    <div className="pm-top">
      <div className="pm-head">
        <span className="pm-head-icon">
          <Icon name={icon} />
        </span>
        <span className="pm-title" title={title}>
          {title}
        </span>
      </div>
      <div className="pm-actions">
        <button className="pm-ok" title={ok.label} aria-label={ok.label} disabled={!ok.enabled} onClick={ok.run}>
          <Icon name={ok.icon} />
        </button>
        <button
          className="pm-cancel"
          title={cancel.label}
          aria-label={cancel.label}
          disabled={!cancel.enabled}
          onClick={cancel.run}
        >
          <Icon name={cancel.icon} />
        </button>
      </div>
    </div>
  );
}

/** Why a page's answer failed, as an alert; the objects the message names are references to them. */
export function ErrorBox({ message }: { readonly message: Message }) {
  return (
    <div className="pm-error" role="alert">
      <Icon name="error" />
      <MessageText message={message} />
    </div>
  );
}

/** A warning of the page: what the kernel has to say about a result it built. */
export function WarningBox({ message }: { readonly message: Message }) {
  return (
    <div className="pm-warning" role="status">
      <Icon name="warning" />
      <MessageText message={message} />
    </div>
  );
}
