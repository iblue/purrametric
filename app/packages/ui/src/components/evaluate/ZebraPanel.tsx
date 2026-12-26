// Zebra stripes: the reflection of a room of parallel stripes that stands in the world or turns with the view, or
// isophotes against a light. A kink between faces
// breaks the stripes (not tangent), a jump of curvature bends them sharply (tangent, not curvature continuous).
import { useUi, useUiContext } from '../../context';
import { changeEvaluateSettings } from '../../ui-store';
import { CheckField, CountField } from '../../features/fields';
import { STRIPE_WIDTH_PERCENT, STRIPES, type ZebraSettings } from '../../evaluate/settings';
import { DirectionField } from './DirectionField';
import { EvaluateFrame, SegmentedField } from './EvaluateFrame';

/** Percent per share, for the dark width of a stripe. */
const PERCENT = 100;

/** The panel of the zebra stripes. */
export function ZebraPanel() {
  const { ui } = useUiContext();
  const on = useUi((state) => state.faceAnalysis === 'zebra');
  const settings = useUi((state) => state.evaluateSettings.zebra);
  const change = (patch: Partial<ZebraSettings>) => {
    changeEvaluateSettings(ui, 'zebra', patch);
    ui.setState({ faceAnalysis: 'zebra' });
  };
  return (
    <EvaluateFrame
      icon="zebra"
      title="command.zebra"
      shown={{ shown: on, change: (shown) => ui.setState({ faceAnalysis: shown ? 'zebra' : null }) }}
    >
      <SegmentedField
        label="zebra.mode"
        stacked
        value={settings.mode}
        options={[
          { value: 'world', label: 'zebra.world' },
          { value: 'view', label: 'zebra.view' },
          { value: 'isophote', label: 'zebra.isophote' },
        ]}
        change={(mode) => change({ mode })}
      />
      <CountField
        label="zebra.stripes"
        value={settings.stripes}
        min={STRIPES.min}
        max={STRIPES.max}
        change={(stripes) => change({ stripes })}
      />
      <CountField
        label="zebra.width"
        value={Math.round(settings.width * PERCENT)}
        min={STRIPE_WIDTH_PERCENT.min}
        max={STRIPE_WIDTH_PERCENT.max}
        change={(width) => change({ width: width / PERCENT })}
      />
      {settings.mode === 'isophote' ? (
        <DirectionField label="zebra.light" value={settings.light} change={(light) => change({ light })} />
      ) : (
        <CheckField label="zebra.turned" checked={settings.turned} change={(turned) => change({ turned })} />
      )}
    </EvaluateFrame>
  );
}
