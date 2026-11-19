// The command toolbar: a bar of command buttons under tabs. The sketch tab comes forward while a sketch is open, and
// the tab of features the user worked on returns when it closes; the debug tab is there where a debugger of the
// kernel is.
import { useEffect, useRef } from 'react';

import { SEPARATOR } from '../commands/command';
import { COMMAND_TABS } from '../commands/registry';
import { useAppState, useUi, useUiContext } from '../context';
import { type CommandTab, withCommandTab } from '../ui-store';
import { CommandButton } from './CommandButton';
import { useCommandContext } from './use-commands';

/** The tabs without a debugger. */
const TABS: readonly CommandTab[] = ['features', 'surfaces', 'sketch', 'evaluate'];

/** The tabs with a debugger. */
const DEBUG_TABS: readonly CommandTab[] = [...TABS, 'debug'];

/** The command toolbar. */
export function CommandToolbar() {
  const context = useCommandContext();
  const { ui, debugger: debug } = useUiContext();
  const { t, uiState } = context;
  const sketching = useAppState((state) => state.mode.kind === 'sketch');
  // The tab follows a sketch that opens or closes, but not the first render, which keeps the tab the page had before a
  // reload, nor the sketch that opens again after it, which was open with that tab. The flag is read in the render in
  // which the sketch opens, before the 3D view takes it as consumed.
  const restoringSketch = useUi((state) => state.restoring?.sketch === true);
  const sketchingBefore = useRef(sketching);
  useEffect(() => {
    if (sketchingBefore.current === sketching) {
      return;
    }
    sketchingBefore.current = sketching;
    if (!restoringSketch) {
      ui.setState(withCommandTab(sketching ? 'sketch' : ui.getState().featureTab));
    }
  }, [sketching, restoringSketch, ui]);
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
