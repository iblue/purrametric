// The command toolbar: a bar of command buttons under tabs. The tab of a mode (the sketch tab for a sketch, the SubD tab
// for a cage) comes forward while the mode is open, and the tab of features the user worked on returns when it ends; the
// debug tab is there where a debugger of the kernel is.
import { useEffect, useRef } from 'react';

import { SEPARATOR } from '../commands/command';
import { COMMAND_TABS } from '../commands/registry';
import { useAppState, useUi, useUiContext } from '../context';
import { MODES } from '../modes/registry';
import { type CommandTab, withCommandTab } from '../ui-store';
import { CommandButton } from './CommandButton';
import { useCommandContext } from './use-commands';

/** The tabs without a debugger. */
const TABS: readonly CommandTab[] = ['features', 'surfaces', 'subd', 'sketch', 'evaluate'];

/** The tabs with a debugger. */
const DEBUG_TABS: readonly CommandTab[] = [...TABS, 'debug'];

/** The command toolbar. */
export function CommandToolbar() {
  const context = useCommandContext();
  const { ui, debugger: debug } = useUiContext();
  const { t, uiState } = context;
  const modeTab = useAppState((state) => MODES[state.mode.kind].tab);
  // The tab follows a mode that opens or ends, but not the first render, which keeps the tab the page had before a
  // reload, nor the mode that opens again after it, which was open with that tab. The flag is read in the render in
  // which the mode opens, before it is taken as consumed.
  const restoringMode = useUi((state) => state.restoring?.tabbed === true);
  const modeTabBefore = useRef(modeTab);
  useEffect(() => {
    if (modeTabBefore.current === modeTab) {
      return;
    }
    modeTabBefore.current = modeTab;
    if (!restoringMode) {
      ui.setState(withCommandTab(modeTab ?? ui.getState().featureTab));
    }
  }, [modeTab, restoringMode, ui]);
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
        {(debug === null ? TABS : DEBUG_TABS).map((candidate) => (
          <button
            key={candidate}
            role="tab"
            aria-selected={candidate === tab}
            className={`cm-tab${candidate === tab ? ' active' : ''}`}
            onClick={() => ui.setState(withCommandTab(candidate))}
          >
            {t(`tab.${candidate}`)}
          </button>
        ))}
      </div>
    </nav>
  );
}
