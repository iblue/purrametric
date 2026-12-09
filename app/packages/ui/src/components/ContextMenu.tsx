// The context menu: commands at the pointer in groups, disabled where they do not apply. A click outside closes it.
import { sectioned } from '../commands/command';
import { commandById } from '../commands/registry';
import { useUi, useUiContext } from '../context';
import type { ContextMenu as ContextMenuState } from '../ui-store';
import { CommandMenu } from './CommandMenu';
import { useCommandContext } from './use-commands';

/** The open context menu, if any; while none is open it renders again only when one opens. */
export function ContextMenu() {
  const menu = useUi((state) => state.menu);
  return menu === null ? null : <OpenContextMenu menu={menu} />;
}

/**
 * The open context menu. It renders again on every change of the state, so that what is enabled stays current.
 */
function OpenContextMenu({ menu }: { readonly menu: ContextMenuState }) {
  const context = useCommandContext();
  const { ui } = useUiContext();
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
