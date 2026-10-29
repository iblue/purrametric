// The context menu: commands at the pointer in groups, disabled where they do not apply. A click outside closes it.
// An item is named by its label alone; its shortcut stands beside the label and in `aria-keyshortcuts`.
import { ariaKeyShortcuts, SEPARATOR, shortcutText } from '../commands/command';
import { commandById } from '../commands/registry';
import { useUiContext } from '../context';
import { Icon } from '../icons';
import { useCommandContext } from './use-commands';

/** The open context menu, if any. */
export function ContextMenu() {
  const context = useCommandContext();
  const { ui } = useUiContext();
  const menu = context.uiState.menu;
  if (!menu) {
    return null;
  }
  const close = () => ui.setState({ menu: null });
  return (
    <div className="ctx-back" onPointerDown={close} onContextMenu={(event) => event.preventDefault()}>
      <div
        className="ctx-menu"
        role="menu"
        style={{ left: menu.at.x, top: menu.at.y }}
        onPointerDown={(event) => event.stopPropagation()}
      >
        {menu.commands.map((id, i) => {
          if (id === SEPARATOR) {
            // oxlint-disable-next-line react/no-array-index-key
            return <div key={`separator-${i}`} className="ctx-sep" role="separator" />;
          }
          const command = commandById(id);
          const enabled = command.enabled(context);
          return (
            <div
              key={id}
              role="menuitem"
              aria-disabled={!enabled}
              aria-keyshortcuts={command.shortcut ? ariaKeyShortcuts(command.shortcut) : undefined}
              className={`ctx-item${enabled ? '' : ' disabled'}`}
              onClick={() => {
                if (enabled) {
                  close();
                  command.run(context);
                }
              }}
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
    </div>
  );
}
