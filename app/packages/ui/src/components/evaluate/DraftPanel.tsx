// Draft analysis: every face in the colour of its draft against the pull direction of a mould, with the legend of the
// three colours.
import { DRAFT_CSS_COLORS } from '@purrametric/viewer/api';

import { useTranslate, useUi, useUiContext } from '../../context';
import { changeEvaluateSettings } from '../../ui-store';
import { MeasureField } from '../../features/fields';
import type { DraftSettings } from '../../evaluate/settings';
import type { MessageKey } from '../../i18n/i18n';
import { DirectionField } from './DirectionField';
import { EvaluateFrame } from './EvaluateFrame';

/** The entries of the legend: the colour of each class of faces and its name. */
const LEGEND: readonly (readonly [keyof typeof DRAFT_CSS_COLORS, MessageKey])[] = [
  ['positive', 'draft.positive'],
  ['negative', 'draft.negative'],
  ['needed', 'draft.needed'],
];

/** The panel of the draft analysis. */
export function DraftPanel() {
  const t = useTranslate();
  const { ui } = useUiContext();
  const on = useUi((state) => state.faceAnalysis === 'draft');
  const settings = useUi((state) => state.evaluateSettings.draft);
  const change = (patch: Partial<DraftSettings>) => {
    changeEvaluateSettings(ui, 'draft', patch);
    ui.setState({ faceAnalysis: 'draft' });
  };
  return (
    <EvaluateFrame
      icon="draft"
      title="command.draft"
      shown={{ shown: on, change: (shown) => ui.setState({ faceAnalysis: shown ? 'draft' : null }) }}
    >
      <DirectionField label="draft.pull" value={settings.pull} change={(pull) => change({ pull })} />
      <MeasureField
        label="draft.angle"
        unit="angle"
        range="acute"
        value={settings.angle}
        change={(angle) => change({ angle })}
      />
      <ul className="evaluate-legend">
        {LEGEND.map(([kind, label]) => (
          <li key={kind}>
            <span className="evaluate-swatch" style={{ background: DRAFT_CSS_COLORS[kind] }} />
            {t(label)}
          </li>
        ))}
      </ul>
    </EvaluateFrame>
  );
}
