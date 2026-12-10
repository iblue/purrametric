// The command toolbar: a bar of panels under tabs, with the search of commands at the right end of the tabs. A panel
// shows its promoted commands as buttons and opens a menu of all its commands. The tab of a mode (the sketch tab for a
// sketch, the SubD tab for a cage) comes forward while the mode is open, and the tab of features the user worked on
// returns when it ends; the debug tab is there where a debugger of the kernel is. An assembly that is the model has the
// tab Assembly instead of the tabs of a part, which come back when a part is open, alone or edited in context.
import { modelAssembly } from '@purrametric/store';
import { useEffect, useRef } from 'react';

import { COMMAND_TAB_PANELS } from '../commands/registry';
import { useAppState, useTranslate, useUi, useUiContext } from '../context';
import { MODES } from '../modes/registry';
import { type CommandTab, withCommandTab } from '../ui-store';
import { BAR_VARIABLES } from './command-bar-layout';
import { CommandSearch } from './CommandSearch';
import { PanelView } from './PanelView';

/** The tabs without a debugger. */
const TABS: readonly CommandTab[] = ['features', 'surfaces', 'subd', 'sketch', 'evaluate'];

/** The tabs with a debugger. */
const DEBUG_TABS: readonly CommandTab[] = [...TABS, 'debug'];

/** The tabs of an assembly that is the model, without a debugger. */
const ASSEMBLY_TABS: readonly CommandTab[] = ['assembly'];

/** The tabs of an assembly that is the model, with a debugger. */
const ASSEMBLY_DEBUG_TABS: readonly CommandTab[] = [...ASSEMBLY_TABS, 'debug'];

/**
 * The tabs of the command toolbar for the document shown: those of an assembly that is the model or those of a part,
 * with the debug tab where a debugger is.
 *
 * # Preconditions
 * None.
 */
export function documentTabs(inAssembly: boolean, debugging: boolean): readonly CommandTab[] {
  if (inAssembly) {
    return debugging ? ASSEMBLY_DEBUG_TABS : ASSEMBLY_TABS;
  }
  return debugging ? DEBUG_TABS : TABS;
}

/** The command toolbar. */
export function CommandToolbar() {
  const { ui, debugger: debug } = useUiContext();
  const t = useTranslate();
  const modeTab = useAppState((state) => MODES[state.mode.kind].tab);
  const inAssembly = useAppState((state) => modelAssembly(state.assembly) !== null);
  const tabs = documentTabs(inAssembly, debug !== null);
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
      ui.setState(withCommandTab(modeTab ?? (inAssembly ? 'assembly' : ui.getState().featureTab)));
    }
  }, [modeTab, restoringMode, ui, inAssembly]);
  // A document of the other kind brings its own tab forward: the tab of the assembly, or the tab of features.
  const chosen = useUi((state) => state.commandTab);
  const featureTab = useUi((state) => state.featureTab);
  const documentTab = inAssembly ? 'assembly' : featureTab;
  const tab = tabs.includes(chosen) ? chosen : documentTab;
  useEffect(() => {
    if (!tabs.includes(ui.getState().commandTab)) {
      ui.setState(withCommandTab(documentTab));
    }
  }, [tabs, documentTab, ui]);
  return (
    <nav className="cmdmgr" style={BAR_VARIABLES}>
      <div className="cm-tools" role="toolbar" aria-label={t(`tab.${tab}`)}>
        {COMMAND_TAB_PANELS[tab].map((entry) => (
          <PanelView key={entry.id} entry={entry} tab={tab} />
        ))}
      </div>
      <div className="cm-tabbar">
        <div className="cm-tabs" role="tablist">
          {tabs.map((candidate) => (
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
        <CommandSearch tabs={tabs} />
      </div>
    </nav>
  );
}
