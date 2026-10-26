// The command toolbar: a bar of command buttons under tabs. The sketch tab comes forward while a sketch is open.
import { useEffect } from 'react';

import { COMMAND_TABS, SEPARATOR } from '../commands/registry';
import { useAppState, useUiContext } from '../context';
import type { CommandTab } from '../ui-store';
import { CommandButton } from './CommandButton';
import { useCommandContext } from './use-commands';

const TABS: readonly CommandTab[] = ['features', 'sketch'];

/** The command toolbar. */
export function CommandToolbar() {
  const context = useCommandContext();
  const { ui } = useUiContext();
  const { t, uiState } = context;
  const sketching = useAppState((state) => state.mode.kind === 'sketch');
  useEffect(() => {
    ui.setState({ commandTab: sketching ? 'sketch' : 'features' });
  }, [sketching, ui]);
  const tab = uiState.commandTab;
  return (
    <nav className="cmdmgr">
      <div className="cm-tools" role="toolbar" aria-label={t(`tab.${tab}`)}>
        {COMMAND_TABS[tab].map((id, i) =>
          id === SEPARATOR ? (
            // oxlint-disable-next-line react/no-array-index-key
            <div key={`separator-${i}`} className="cm-sep" />
          ) : (
            <CommandButton key={id} id={id} context={context} look="manager" />
          ),
        )}
      </div>
      <div className="cm-tabs" role="tablist">
        {TABS.map((candidate) => (
          <button
            key={candidate}
            role="tab"
            aria-selected={candidate === tab}
            className={`cm-tab${candidate === tab ? ' active' : ''}`}
            onClick={() => ui.setState({ commandTab: candidate })}
          >
            {t(`tab.${candidate}`)}
          </button>
        ))}
      </div>
    </nav>
  );
}
