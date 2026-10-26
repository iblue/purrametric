// The left column: the feature tree and the feature settings under tabs. The feature settings comes forward when a
// page or a sketch opens, the tree when the user is back in the model. On the Debug tab of the command toolbar it
// shows the debugger instead.
import { useState } from 'react';

import { useAppState, useTranslate, useUi } from '../context';
import { Icon } from '../icons';
import { DebugPanel } from './DebugPanel';
import { FeatureTree } from './FeatureTree';
import { panelStyle } from './panel-style';
import { FeatureSettings } from './FeatureSettings';

type LeftTab = 'tree' | 'pm';

/** The left column. */
export function LeftPanel() {
  const t = useTranslate();
  const inModel = useAppState((state) => state.mode.kind === 'model');
  // The tab the user chose, valid while the mode stays what it was when choosing; a new mode brings its own tab.
  const [choice, setChoice] = useState<{ readonly inModel: boolean; readonly tab: LeftTab } | null>(null);
  const tab: LeftTab = choice?.inModel === inModel ? choice.tab : inModel ? 'tree' : 'pm';
  const setTab = (chosen: LeftTab) => setChoice({ inModel, tab: chosen });
  const debugging = useUi((state) => state.commandTab === 'debug');
  const width = useUi((state) => state.panels.leftWidth);
  const style = panelStyle('--left-width', width);
  if (debugging) {
    return (
      <aside className="left" style={style}>
        <DebugPanel />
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
