// The sides of the faces: the front of every face, out of which its normal points, and its back in two colours, with
// their legend. A solid shows only fronts; a sheet shows which way it faces.
import { SIDE_CSS_COLORS } from '@purrametric/viewer/api';

import { useTranslate, useUi, useUiContext } from '../../context';
import type { MessageKey } from '../../i18n/i18n';
import { EvaluateFrame } from './EvaluateFrame';

/** The entries of the legend: the colour of each side and its name. */
const LEGEND: readonly (readonly [keyof typeof SIDE_CSS_COLORS, MessageKey])[] = [
  ['front', 'sides.front'],
  ['back', 'sides.back'],
];

/** The panel of the sides of the faces. */
export function SidesPanel() {
  const t = useTranslate();
  const { ui } = useUiContext();
  const on = useUi((state) => state.faceAnalysis === 'sides');
  return (
    <EvaluateFrame
      icon="sides"
      title="command.sides"
      shown={{ shown: on, change: (shown) => ui.setState({ faceAnalysis: shown ? 'sides' : null }) }}
    >
      <ul className="evaluate-legend">
        {LEGEND.map(([side, label]) => (
          <li key={side}>
            <span className="evaluate-swatch" style={{ background: SIDE_CSS_COLORS[side] }} />
            {t(label)}
          </li>
        ))}
      </ul>
    </EvaluateFrame>
  );
}
