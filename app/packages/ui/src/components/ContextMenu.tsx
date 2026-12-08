// The context menu: commands at the pointer in groups, disabled where they do not apply. A click outside closes it.
import { sectioned } from '../commands/command';
import { commandById } from '../commands/registry';
import { useUiContext } from '../context';
import { CommandMenu } from './CommandMenu';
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
      <div className="ctx-place" style={{ left: menu.at.x, top: menu.at.y }}>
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
