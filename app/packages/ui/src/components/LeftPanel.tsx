// The left column: the feature tree and the feature settings under tabs. The feature settings comes forward when a page
// or a sketch opens, or a command of the sketch asks for a value, the tree when the user is back in the model. On the
// Debug tab of the command toolbar it shows the debugger and the part tests under tabs instead, on the Evaluate tab the
// tool that is open there (the mass properties, the X-Ray).
import { useState } from 'react';

import { useAppState, useTranslate, useUi, useUiContext } from '../context';
import { Icon } from '../icons';
import { DebugPanel } from './DebugPanel';
import { FeatureTree } from './FeatureTree';
import { MassPropertiesPanel } from './MassPropertiesPanel';
import { PartTestsPanel } from './PartTestsPanel';
import { panelStyle } from './panel-style';
import { FeatureSettings } from './FeatureSettings';
import { XRayPanel } from './XRayPanel';

type LeftTab = 'tree' | 'pm';

/** The left column of the Debug tab: the debugger and, where the build has them, the part tests. */
function DebugColumn() {
  const t = useTranslate();
  const { ui, partTests } = useUiContext();
  const column = useUi((state) => state.debugColumn);
  const shown = partTests === null ? 'debugger' : column;
  return (
    <>
      {partTests !== null && (
        <div className="left-tabs" role="tablist">
          {(
            [
              ['debugger', 'debug', 'debug.tabDebugger'],
              ['tests', 'tests', 'command.partTests'],
            ] as const
          ).map(([id, icon, label]) => (
            <button
              key={id}
              role="tab"
              aria-selected={shown === id}
              className={`left-tab left-tab-labelled${shown === id ? ' active' : ''}`}
              title={t(label)}
              onClick={() => ui.setState({ debugColumn: id })}
            >
              <Icon name={icon} />
              {t(label)}
            </button>
          ))}
        </div>
      )}
      {shown === 'debugger' ? <DebugPanel /> : <PartTestsPanel />}
    </>
  );
}

/** The left column. */
export function LeftPanel() {
  const t = useTranslate();
  const inModel = useAppState((state) => state.mode.kind === 'model');
  const asking = useUi((state) => state.dimension?.place.kind === 'page');
  // The tab the user chose, valid while the mode and the page of a value stay what they were when choosing; a new mode
  // or page brings its own tab.
  const [choice, setChoice] = useState<{
    readonly inModel: boolean;
    readonly asking: boolean;
    readonly tab: LeftTab;
  } | null>(null);
  const tab: LeftTab = choice?.inModel === inModel && choice.asking === asking ? choice.tab : inModel ? 'tree' : 'pm';
  const setTab = (chosen: LeftTab) => setChoice({ inModel, asking, tab: chosen });
  const debugging = useUi((state) => state.commandTab === 'debug');
  const tool = useUi((state) => (state.commandTab === 'evaluate' ? state.evaluateTool : null));
  const width = useUi((state) => state.panels.leftWidth);
  const style = panelStyle('--left-width', width);
  if (debugging) {
    return (
      <aside className="left" style={style}>
        <DebugColumn />
      </aside>
    );
  }
  if (tool !== null) {
    return (
      <aside className="left" style={style}>
        {tool === 'xray' ? <XRayPanel /> : <MassPropertiesPanel />}
      </aside>
    );
  }
  return (
    <aside className="left" style={style}>
      <div className="left-tabs" role="tablist">
        <button
          role="tab"
          aria-selected={tab === 'tree'}
          className={`left-tab${tab === 'tree' ? ' active' : ''}`}
          title={t('left.tree')}
          aria-label={t('left.tree')}
          onClick={() => setTab('tree')}
        >
          <Icon name="part" />
        </button>
        <button
          role="tab"
          aria-selected={tab === 'pm'}
          className={`left-tab${tab === 'pm' ? ' active' : ''}`}
          title={t('left.pm')}
          aria-label={t('left.pm')}
          onClick={() => setTab('pm')}
        >
          <Icon name="edit" />
        </button>
      </div>
      {tab === 'tree' ? <FeatureTree /> : <FeatureSettings />}
    </aside>
  );
}
