// The left column: the feature tree (or the tree of an assembly) and the feature settings under tabs. The feature settings comes forward when a page
// or a sketch opens, or a command of the sketch asks for a value, the tree when the user is back in the model. On the
// Debug tab of the command toolbar it shows the debugger and the part tests under tabs instead, on the Evaluate tab the
// tool that is open there.
import { modelAssembly } from '@purrametric/store';
import { type ComponentType, useState } from 'react';

import { AssemblyProblems } from '../assembly/AssemblyProblems';
import { AssemblyTree } from '../assembly/AssemblyTree';
import { useAppState, useTranslate, useUi, useUiContext } from '../context';
import { Icon } from '../icons';
import { DebugPanel } from './DebugPanel';
import { FeatureTree } from './FeatureTree';
import { MassPropertiesPanel } from './MassPropertiesPanel';
import { PartTestsPanel } from './PartTestsPanel';
import { panelStyle } from './panel-style';
import { FeatureSettings } from './FeatureSettings';
import { AppearancePanel } from './evaluate/AppearancePanel';
import { CombPanel } from './evaluate/CombPanel';
import { ContinuityPanel } from './evaluate/ContinuityPanel';
import { ContourPanel } from './evaluate/ContourPanel';
import { CurvaturePanel } from './evaluate/CurvaturePanel';
import { DraftPanel } from './evaluate/DraftPanel';
import { InterferencePanel } from './evaluate/InterferencePanel';
import { MeasurePanel } from './evaluate/MeasurePanel';
import { SectionPanel } from './evaluate/SectionPanel';
import { SidesPanel } from './evaluate/SidesPanel';
import { XRayPanel } from './evaluate/XRayPanel';
import { ZebraPanel } from './evaluate/ZebraPanel';
import { type EvaluateTool, shownEvaluateTool } from '../ui-store';

type LeftTab = 'tree' | 'pm';

/** The panel of each Evaluate tool. */
const EVALUATE_PANELS: Readonly<Record<EvaluateTool, ComponentType>> = {
  measure: MeasurePanel,
  massProperties: MassPropertiesPanel,
  interference: InterferencePanel,
  section: SectionPanel,
  zebra: ZebraPanel,
  contours: ContourPanel,
  sides: SidesPanel,
  draftAnalysis: DraftPanel,
  curvature: CurvaturePanel,
  comb: CombPanel,
  continuity: ContinuityPanel,
  appearance: AppearancePanel,
  xray: XRayPanel,
};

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
  // The tree of the assembly that is the model; a part, alone or edited in context, has its feature tree.
  const assembly = useAppState((state) => modelAssembly(state.assembly));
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
  const tool = useUi(shownEvaluateTool);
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
    const ToolPanel = EVALUATE_PANELS[tool];
    return (
      <aside className="left" style={style}>
        <ToolPanel />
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
          title={t(assembly === null ? 'left.tree' : 'left.assemblyTree')}
          aria-label={t(assembly === null ? 'left.tree' : 'left.assemblyTree')}
          onClick={() => setTab('tree')}
        >
          <Icon name={assembly === null ? 'part' : 'assembly'} />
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
      {tab === 'tree' && <AssemblyProblems />}
      {tab === 'pm' ? <FeatureSettings /> : assembly === null ? <FeatureTree /> : <AssemblyTree view={assembly.view} />}
    </aside>
  );
}
